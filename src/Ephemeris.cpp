#include "Ephemeris.h"

#include <cmath>
#include <fstream>
#include <numbers>
#include <stdexcept>
#include <string>

namespace apollo
{
namespace
{
constexpr double tau = 2.0 * std::numbers::pi;

Vector cross(Vector a, Vector b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vector unit(Vector v)
{
    const auto norm = length(v);
    if (!(norm > 0.0) || !std::isfinite(norm))
    {
        throw std::domain_error("The reference vector must have a finite, nonzero length.");
    }
    return v * (1.0 / norm);
}

struct Harmonic
{
    double amplitude;
    double phase_turns;
    double turns_per_day;

    double correction(double days) const
    {
        return amplitude * std::sin(tau * (phase_turns + turns_per_day * days));
    }
};
} // namespace

Vector operator+(Vector a, Vector b)
{
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
Vector operator*(Vector v, double s)
{
    return {v.x * s, v.y * s, v.z * s};
}
double length(Vector v)
{
    return std::hypot(v.x, v.y, v.z);
}

Directions luminary_positions(double epoch_days)
{
    // RATESP and VAL67 specify angular quantities in revolutions.
    constexpr Harmonic monthly{.01726666666, .530784445, .036291712};
    constexpr Harmonic secondary{.003505277, .585365625, .03125};
    constexpr Harmonic annual{.005325277, -.01106341036, .002737925};

    const double moon = tau * (.815282336 + .03660098 * epoch_days -
                               monthly.correction(epoch_days) - secondary.correction(epoch_days));
    const double sun = tau * (.274674910 + .00273779 * epoch_days - annual.correction(epoch_days));
    const double node = tau * (.986209499 - .00014719 * epoch_days);
    const auto project = [](double longitude, double latitude_term)
    {
        const double s = std::sin(longitude);
        return unit({std::cos(longitude), .91745 * s - .03571 * latitude_term,
                     .39784 * s + .082354 * latitude_term});
    };
    return {project(moon, std::sin(moon - node)), project(sun, 0)};
}

StateVectors comanche_positions(const ComancheLoad& load, double elapsed_seconds)
{
    const double t = elapsed_seconds - load.midpoint_seconds;
    // Differentiate Horner's recurrence before incorporating each coefficient.
    Vector position = load.lunar_coefficients.front();
    Vector velocity{};
    for (std::size_t i = 1; i < load.lunar_coefficients.size(); ++i)
    {
        velocity = velocity * t + position;
        position = position * t + load.lunar_coefficients[i];
    }
    const auto radial = unit(load.solar_position_m);
    const auto normal = unit(cross(radial, unit(load.solar_velocity_mps)));
    const auto tangent = cross(normal, load.solar_position_m);
    const double angle = load.solar_rate_rad_per_second * t;
    return {position, velocity,
            load.solar_position_m * std::cos(angle) + tangent * std::sin(angle)};
}

ComancheLoad example_load()
{
    ComancheLoad load;
    load.lunar_coefficients[8] = {0, 1020, 0};
    load.lunar_coefficients[9] = {384400000, 0, 0};
    load.solar_position_m = {149597870700, 0, 0};
    load.solar_velocity_mps = {0, 29780, 0};
    load.solar_rate_rad_per_second = tau / (365.25 * 86400.0);
    return load;
}

ComancheLoad read_load(const std::filesystem::path& path)
{
    std::ifstream input(path);
    if (!input)
    {
        throw std::runtime_error("Cannot open the Comanche load file.");
    }
    auto scalar = [&]
    {
        double value{};
        if (!(input >> value) || !std::isfinite(value))
        {
            throw std::runtime_error("Expected a finite number in the Comanche load file.");
        }
        return value;
    };
    auto vector = [&] { return Vector{scalar(), scalar(), scalar()}; };
    ComancheLoad load;
    load.midpoint_seconds = scalar();
    for (auto& coefficient : load.lunar_coefficients)
    {
        coefficient = vector();
    }
    load.solar_position_m = vector();
    load.solar_velocity_mps = vector();
    load.solar_rate_rad_per_second = scalar();
    std::string extra;
    if (input >> extra)
    {
        throw std::runtime_error("Unexpected trailing data in the Comanche load.");
    }
    (void)comanche_positions(load, load.midpoint_seconds);
    return load;
}
} // namespace apollo
