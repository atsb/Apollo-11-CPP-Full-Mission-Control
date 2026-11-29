#pragma once

#include <array>
#include <filesystem>

namespace apollo
{
struct Vector
{
    double x{}, y{}, z{};
};
Vector operator+(Vector a, Vector b);
Vector operator*(Vector a, double scale);
double length(Vector value);

struct Directions
{
    Vector moon;
    Vector sun;
};

// Time is measured in days from 00:00 on 1 July 1969.
Directions luminary_positions(double epoch_days);

struct ComancheLoad
{
    double midpoint_seconds{};
    std::array<Vector, 10> lunar_coefficients{};
    Vector solar_position_m{};
    Vector solar_velocity_mps{};
    double solar_rate_rad_per_second{};
};

struct StateVectors
{
    Vector moon_m;
    Vector moon_mps;
    Vector sun_m;
};

ComancheLoad example_load();
ComancheLoad read_load(const std::filesystem::path& path);
StateVectors comanche_positions(const ComancheLoad& load, double elapsed_seconds);
} // namespace apollo
