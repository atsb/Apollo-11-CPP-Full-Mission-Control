#pragma once
#include <cstdint>
#include "RopeCheckpoint.h"

struct RopePeripheralState
{
    struct Fifo
    {
        int Ptr{}, Size{}, IntervalType{};
        std::uint64_t NextUpdate{};
        std::int32_t Counts[128]{};
    };
    Fifo fifos[3]{};
    int checker{}, trap{}, cdux{}, cduy{}, cduz{};
    unsigned gyroCount{}, oldChannel14{}, gyroTimer{}, imuChannel14{};
    std::uint64_t imuCduCount{};
    int pitch{}, yaw{}, roll{}, inhibit{};
    template <class A> void fields(A& a)
    {
        for (auto& f : fifos)
        {
            a(f.Ptr);
            a(f.Size);
            a(f.IntervalType);
            a(f.NextUpdate);
            apollo::checkpoint::array(a, f.Counts);
        }
        a(checker);
        a(trap);
        a(cdux);
        a(cduy);
        a(cduz);
        a(gyroCount);
        a(oldChannel14);
        a(gyroTimer);
        a(imuChannel14);
        a(imuCduCount);
        a(pitch);
        a(yaw);
        a(roll);
        a(inhibit);
    }
    void validate() const
    {
        if (checker < 0 || checker >= 3 || (inhibit != 0 && inhibit != 1))
            throw std::runtime_error("Invalid peripheral checkpoint.");
        for (const auto& f : fifos)
            if (f.Ptr < 0 || f.Ptr >= 128 || f.Size < 0 || f.Size > 128 || f.IntervalType < 0 ||
                f.IntervalType > 2)
                throw std::runtime_error("Invalid CDU FIFO checkpoint.");
    }
};
RopePeripheralState capture_rope_peripherals();
void restore_rope_peripherals(const RopePeripheralState& state);
