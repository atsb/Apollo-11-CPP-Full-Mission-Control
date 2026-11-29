#pragma once
#include "Dsky.h"
#include "RopeCheckpoint.h"
#include <cstdint>
#include <filesystem>
#include <functional>
#include <deque>
#include <utility>
#include <memory>
#include <optional>
namespace apollo
{
class RopeComputer
{
  public:
    explicit RopeComputer(std::function<void(ChannelWord)> output);
    ~RopeComputer();
    void boot(const std::filesystem::path& rope, bool command_module);
    void tick();
    bool input(unsigned channel, unsigned value, unsigned mask);
    void increment(unsigned address, unsigned type);
    std::uint64_t cycles() const;
    unsigned erasable(unsigned address) const;
    void save(const std::filesystem::path& path) const;
    void load(const std::filesystem::path& path);
    void load_imu_ground(const std::filesystem::path& path);
    void load_nassp(const std::filesystem::path& path);
    void load_nassp_text(std::string_view text);
    void write_checkpoint(checkpoint::Writer& writer) const;
    void read_checkpoint(checkpoint::Reader& reader, bool includes_radar);
    void set_radar_load(bool enabled);
    bool radar_load_enabled() const
    {
        return radar_load_;
    }
    std::uint64_t radar_pulses() const
    {
        return radar_pulses_;
    }
    void emit(ChannelWord word);
    void set_ideal_radar(std::optional<double> range_m);
    void clear_ideal_radar()
    {
        ideal_radar_word_.reset();
    }
    std::optional<unsigned> radar_sample(unsigned selector) const;
    bool service_counter();

  private:
    struct State;
    std::unique_ptr<State> state_;
    std::function<void(ChannelWord)> output_;
    std::optional<unsigned> ideal_radar_word_;
    unsigned remainder_{};
    bool command_module_{};
    bool radar_load_{};
    unsigned radar_phase_{};
    std::uint64_t radar_pulses_{};
    std::deque<std::pair<unsigned, unsigned>> counters_;
};
} // namespace apollo
