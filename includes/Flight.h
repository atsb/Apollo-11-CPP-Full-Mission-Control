#pragma once

#include "Dsky.h"

#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <string_view>
#include <utility>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace apollo
{
enum class Vehicle
{
    command_module,
    lunar_module
};

class RopeComputer;

class FlightComputer
{
  public:
    explicit FlightComputer(const std::filesystem::path& data_directory);
    ~FlightComputer();
    FlightComputer(const FlightComputer&) = delete;
    FlightComputer& operator=(const FlightComputer&) = delete;
    void boot(Vehicle vehicle, const std::filesystem::path& pad = {});
    void boot_rope(Vehicle vehicle);
    bool rope_mode() const
    {
        return static_cast<bool>(rope_);
    }
    std::uint64_t machine_cycles() const;
    void set_radar_load(bool enabled);
    void set_ideal_radar(std::optional<double> range_m);
    void clear_ideal_radar();
    bool radar_load_enabled() const;
    std::uint64_t radar_pulses() const;
    unsigned erasable(unsigned address) const;
    void save_erasable(const std::filesystem::path& path) const;
    void load_erasable(const std::filesystem::path& path);
    void load_imu_ground(const std::filesystem::path& path);
    void load_nassp(const std::filesystem::path& path);
    void load_nassp_text(std::string_view text);
    std::array<unsigned, 3> alarms() const;
    void save_checkpoint(const std::filesystem::path& path) const;
    void load_checkpoint(const std::filesystem::path& path);
    void step();
    int thrust_counter() const;
    std::int64_t thrust_drive_pulses() const
    {
        return thrust_drive_pulses_;
    }
    void enqueue(std::string_view sequence);
    void proceed(unsigned hold_centiseconds = 50);
    bool input(unsigned channel, unsigned value, unsigned mask = 077777);
    void increment_counter(unsigned address, unsigned type);
    void observe(std::function<void(ChannelWord)> observer)
    {
        observer_ = std::move(observer);
    }

    Vehicle vehicle() const
    {
        return vehicle_;
    }
    std::uint64_t centiseconds() const
    {
        return centiseconds_;
    }
    const Display& display() const
    {
        return display_;
    }
    void output(ChannelWord word);
    unsigned channel(unsigned index) const
    {
        return channels_.at(index);
    }

  private:
    enum class EventKind : std::uint8_t
    {
        key,
        proceed,
        input,
        counter
    };
    struct Event
    {
        std::uint64_t time;
        EventKind kind;
        unsigned a, b, c;
    };
    void boot_native(Vehicle vehicle, std::string pad_text, std::string snapshot_text = {});
    void record(EventKind kind, unsigned a, unsigned b = 0, unsigned c = 0);
    void save_native_checkpoint(const std::filesystem::path& path) const;
    void load_native_checkpoint(const std::filesystem::path& path);
    std::int64_t thrust_drive_pulses_{};
    std::vector<Event> events_;
    std::string pad_text_;
    std::string snapshot_text_;
    bool internal_input_{};
    std::unique_ptr<RopeComputer> rope_;
    std::filesystem::path data_directory_;
    Vehicle vehicle_{Vehicle::lunar_module};
    std::uint64_t centiseconds_{};
    std::uint64_t next_key_{};
    std::uint64_t release_pro_{};
    std::deque<unsigned> keys_;
    std::array<unsigned, 256> channels_{};
    Display display_;
    std::function<void(ChannelWord)> observer_;
};
} // namespace apollo
