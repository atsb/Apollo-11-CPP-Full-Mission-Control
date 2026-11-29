#pragma once
#include "Ephemeris.h"
#include "Flight.h"
#include <array>
#include <cstdint>
#include <optional>

namespace apollo
{
// Experimental spherical-Moon plant. SI units throughout; the simulation
// frame is independent of the AGC's navigation frame until explicitly aligned.
enum class Stage
{
    descent,
    ascent
};
struct PlantState
{
    Vector position{}, velocity{}, specific_force{};
    double elapsed{}, dry_mass{}, fuel{}, thrust{}, throttle{}, pitch{};
    double altitude{}, vertical_speed{}, horizontal_speed{};
    std::optional<double> radar_range_m;
    bool engine_command{}, contact{}, crashed{}, depleted{};
    std::array<std::int64_t, 3> pipa_counts{};
};
class LunarPlant
{
  public:
    static constexpr double radius = 1737400.0;
    static constexpr double mu = 4.9048695e12;
    static constexpr double dt = 0.01;
    void reset(Stage stage, double altitude, double radial_speed, double tangential_speed);
    void set_pitch(double degrees);
    std::optional<double> ideal_range() const;
    void set_throttle(double fraction);
    double requested_throttle() const
    {
        return requested_throttle_;
    }
    void set_alignment(const std::array<Vector, 3>& axes);
    std::array<int, 3> advance(bool engine);
    const PlantState& state() const
    {
        return state_;
    }
    Stage stage() const
    {
        return stage_;
    }

  private:
    PlantState state_{};
    Stage stage_{Stage::descent};
    std::array<Vector, 3> axes_{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    std::array<double, 3> residual_{};
    double requested_throttle_{0.1};
    Vector gravity(Vector position) const;
    void update_telemetry();
};
// Coordinates the 100 Hz plant with either existing AGC execution mode.
// Only channel 011 ignition/cutoff and PIPA feedback are enabled by default.
class FlightLab
{
  public:
    void start(FlightComputer& flight, Stage stage, double altitude, double radial_speed,
               double tangential_speed);
    void stop()
    {
        active_ = false;
    }
    void step(FlightComputer& flight);
    bool active() const
    {
        return active_;
    }
    LunarPlant& plant()
    {
        return plant_;
    }
    const LunarPlant& plant() const
    {
        return plant_;
    }
    void set_auto_throttle(bool enabled)
    {
        if (enabled && !auto_throttle_)
            throttle_command_ = plant_.requested_throttle();
        auto_throttle_ = enabled;
    }
    bool auto_throttle() const
    {
        return auto_throttle_;
    }
    void set_radar_feedback(bool enabled)
    {
        radar_feedback_ = enabled;
    }
    bool radar_feedback() const
    {
        return radar_feedback_;
    }

  private:
    LunarPlant plant_;
    bool active_{}, auto_throttle_{}, radar_feedback_{};
    std::uint64_t expected_tick_{};
    double throttle_command_{0.1};
};
} // namespace apollo
