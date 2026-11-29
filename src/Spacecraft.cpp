#include "Spacecraft.h"
#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace apollo
{
namespace
{
double dot(Vector a, Vector b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Vector cross(Vector a, Vector b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Vector unit(Vector a)
{
    const auto n = length(a);
    if (n < 1e-12)
        throw std::logic_error("Invalid direction");
    return a * (1 / n);
}
bool finite(Vector a)
{
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}
} // namespace
void LunarPlant::reset(Stage stage, double altitude, double radial_speed, double tangential_speed)
{
    if (!std::isfinite(altitude) || altitude < 0 || altitude > 1e7 ||
        !std::isfinite(radial_speed) || !std::isfinite(tangential_speed) ||
        std::abs(radial_speed) > 5000 || std::abs(tangential_speed) > 5000)
        throw std::invalid_argument("Invalid lunar plant initial conditions.");
    stage_ = stage;
    state_ = {};
    residual_ = {};
    axes_ = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    state_.position = {radius + altitude, 0, 0};
    state_.velocity = {radial_speed, tangential_speed, 0};
    // Representative masses, not an Apollo 11 mass-property reconstruction.
    state_.dry_mass = stage == Stage::ascent ? 2300 : 6800;
    state_.fuel = stage == Stage::ascent ? 2350 : 8200;
    requested_throttle_ = stage == Stage::ascent ? 1.0 : 0.1;
    state_.contact = altitude == 0 && radial_speed <= 0 && tangential_speed == 0;
    update_telemetry();
}
void LunarPlant::set_pitch(double degrees)
{
    if (!std::isfinite(degrees) || degrees < -180 || degrees > 180)
        throw std::invalid_argument("Pitch must be -180..180 degrees.");
    state_.pitch = degrees;
    state_.radar_range_m = ideal_range();
}
void LunarPlant::set_throttle(double fraction)
{
    if (!std::isfinite(fraction) || fraction < 0 || fraction > 1)
        throw std::invalid_argument("Throttle must be 0..1.");
    requested_throttle_ = fraction;
}
void LunarPlant::set_alignment(const std::array<Vector, 3>& axes)
{
    for (unsigned i = 0; i < 3; ++i)
    {
        if (!finite(axes[i]) || std::abs(length(axes[i]) - 1) > 0.002)
            throw std::invalid_argument("Platform axes must be unit vectors.");
        for (unsigned j = 0; j < i; ++j)
            if (std::abs(dot(axes[i], axes[j])) > 0.002)
                throw std::invalid_argument("Platform axes must be orthogonal.");
    }
    if (dot(cross(axes[0], axes[1]), axes[2]) < 0.998)
        throw std::invalid_argument("Platform axes must be right-handed.");
    axes_ = axes;
}
Vector LunarPlant::gravity(Vector position) const
{
    const double r = length(position);
    return position * (-mu / (r * r * r));
}
// Ideal beam opposite the main-engine thrust direction. A spherical
// intersection is used instead of reporting altitude when the beam is tilted.
// The real LM antenna's mounting geometry and Doppler beams are not modeled.
std::optional<double> LunarPlant::ideal_range() const
{
    const auto up = unit(state_.position);
    const auto along = unit(cross({0, 0, 1}, up));
    const double angle = state_.pitch * std::numbers::pi / 180;
    const auto beam = up * (-std::cos(angle)) + along * (-std::sin(angle));
    const double b = dot(state_.position, beam);
    const double c = std::max(0.0, dot(state_.position, state_.position) - radius * radius);
    const double discriminant = b * b - c;
    if (b >= 0 || discriminant < 0)
        return std::nullopt;
    return c / (-b + std::sqrt(discriminant));
}
void LunarPlant::update_telemetry()
{
    const auto up = unit(state_.position);
    state_.altitude = std::max(0.0, length(state_.position) - radius);
    state_.vertical_speed = dot(state_.velocity, up);
    state_.horizontal_speed = length(state_.velocity + up * (-state_.vertical_speed));
    state_.radar_range_m = ideal_range();
}
std::array<int, 3> LunarPlant::advance(bool engine)
{
    state_.engine_command = engine;
    const auto up = unit(state_.position);
    const auto along = unit(cross({0, 0, 1}, up));
    const double angle = state_.pitch * std::numbers::pi / 180;
    const Vector direction = up * std::cos(angle) + along * std::sin(angle);
    const double rated = stage_ == Stage::ascent ? 15600 : 45000;
    const double exhaust = stage_ == Stage::ascent ? 3030 : 3050;
    const double target = engine && !state_.crashed && state_.fuel > 0
                              ? (stage_ == Stage::ascent ? 1.0 : requested_throttle_)
                              : 0.0;
    // A first-order DPS actuator; APS is fixed-thrust. Cutoff is immediate.
    state_.throttle = target == 0 ? 0
                      : stage_ == Stage::ascent
                          ? 1.0
                          : state_.throttle + (target - state_.throttle) * (-std::expm1(-dt / 0.2));
    state_.thrust = std::min(rated * state_.throttle, state_.fuel * exhaust / dt);
    const double used = state_.thrust * dt / exhaust;
    const double mass = state_.dry_mass + state_.fuel - used * 0.5;
    state_.fuel = std::max(0.0, state_.fuel - used);
    state_.depleted = state_.fuel == 0;
    const Vector force = direction * (state_.thrust / mass);
    const Vector g = gravity(state_.position);
    state_.specific_force = force;
    if (state_.crashed || (state_.contact && dot(force + g, up) <= 0))
    {
        state_.velocity = {};
        state_.specific_force = g * (-1);
    }
    else
    {
        state_.contact = false;
        const Vector half = state_.velocity + (g + force) * (dt * 0.5);
        const Vector next = state_.position + half * dt;
        state_.velocity = half + (gravity(next) + force) * (dt * 0.5);
        state_.position = next;
        if (length(next) <= radius)
        {
            const auto normal = unit(next);
            const auto impact = length(state_.velocity);
            state_.crashed = impact > 3.0; // Sandbox contact threshold, not a landing-gear model.
            state_.contact = true;
            state_.position = normal * radius;
            state_.velocity = {};
        }
    }
    state_.elapsed += dt;
    update_telemetry();
    // PIPAs integrate proper acceleration, not gravitational acceleration.
    // Luminary's nominal pulse quantum is 0.01 m/s. Preserve fractions.
    std::array<int, 3> pulses{};
    for (unsigned i = 0; i < 3; ++i)
    {
        residual_[i] += dot(state_.specific_force, axes_[i]) * dt / 0.01;
        pulses[i] = static_cast<int>(std::trunc(residual_[i]));
        residual_[i] -= pulses[i];
        state_.pipa_counts[i] += pulses[i];
    }
    return pulses;
}
void FlightLab::start(FlightComputer& flight, Stage stage, double altitude, double radial_speed,
                      double tangential_speed)
{
    if (flight.vehicle() != Vehicle::lunar_module)
        throw std::logic_error("The lunar plant requires Luminary.");
    if (radar_feedback_ && flight.rope_mode())
        flight.set_ideal_radar(std::nullopt);
    plant_.reset(stage, altitude, radial_speed, tangential_speed);
    radar_feedback_ = false;
    auto_throttle_ = false;
    throttle_command_ = stage == Stage::ascent ? 1.0 : 0.1;
    expected_tick_ = flight.centiseconds();
    active_ = true;
}
void FlightLab::step(FlightComputer& flight)
{
    if (!active_)
    {
        flight.step();
        return;
    }
    if (flight.vehicle() != Vehicle::lunar_module || flight.centiseconds() != expected_tick_)
    {
        active_ = false;
        throw std::logic_error("AGC state changed; initialise the spacecraft again.");
    }
    if (radar_feedback_ && !flight.rope_mode())
    {
        active_ = false;
        throw std::logic_error("Ideal radar feedback requires rope mode.");
    }
    // Drain the descent-engine output counter through its actual DINC pulse
    // interface. The host drain bandwidth is experimental (128 pulses/tick).
    const auto previous = flight.thrust_drive_pulses();
    if (auto_throttle_ && plant_.stage() == Stage::descent && (flight.channel(014) & 010))
    {
        const unsigned count =
            static_cast<unsigned>(std::min(128, std::abs(flight.thrust_counter())));
        for (unsigned i = 0; i < count; ++i)
            flight.increment_counter(055, 4);
    }
    const auto pulses =
        plant_.advance((flight.channel(011) & 010000) != 0 && (flight.channel(011) & 020000) == 0);
    for (unsigned axis = 0; axis < 3; ++axis)
    {
        const int count = pulses[axis];
        for (int n = 0; n < std::abs(count); ++n)
            flight.increment_counter(037 + axis, count > 0 ? 0 : 2);
    }
    if (radar_feedback_)
    {
        if (!flight.rope_mode())
            throw std::logic_error("Ideal radar feedback requires Luminary rope mode.");
        flight.set_ideal_radar(plant_.state().radar_range_m);
    }
    try
    {
        flight.step();
    }
    catch (...)
    {
        flight.clear_ideal_radar();
        active_ = false;
        throw;
    }
    flight.clear_ideal_radar();
    if (auto_throttle_ && plant_.stage() == Stage::descent)
    {
        throttle_command_ = std::clamp(
            throttle_command_ + (flight.thrust_drive_pulses() - previous) * 12.532 / 45000.0, 0.1,
            1.0);
        plant_.set_throttle(throttle_command_);
    }
    expected_tick_ = flight.centiseconds();
}
} // namespace apollo
