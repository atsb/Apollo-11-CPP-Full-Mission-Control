#include "RopeRopeComputer.h"
#include "RopeAgcEngine.h"
#include "RopePeripheralState.h"
#include "RopeNasspSnapshot.h"
#include <cstring>
#include <array>
#include <fstream>
#include <iterator>
#include <cmath>
#include <stdexcept>
#include <utility>

void reset_rope_peripherals();

// Connect the embedded CPU directly to the local host without a socket transport.
void ChannelOutput(agc_t* state, int channel, int value)
{
    // The upstream socket API normally latches the superbank selection.
    // The oracle's NullAPI omits this, which breaks bank 40–43 execution.
    if (channel == 007)
        state->OutputChannel7 = static_cast<int16_t>(value & 0160);
    if (auto* host = static_cast<apollo::RopeComputer*>(state->agc_clientdata))
        host->emit({static_cast<unsigned>(channel), static_cast<unsigned>(value) & 077777u});
}
int ChannelInput(agc_t* state)
{
    auto* host = static_cast<apollo::RopeComputer*>(state->agc_clientdata);
    return host && host->service_counter() ? 1 : 0;
}
void ChannelRoutine(agc_t*)
{
}
void RequestRadarData(agc_t* state)
{
    if (auto* host = static_cast<apollo::RopeComputer*>(state->agc_clientdata))
    {
        if (auto sample = host->radar_sample(static_cast<unsigned>(state->InputChannel[013]) & 7u))
            state->Erasable[0][RegRNRAD] = static_cast<int16_t>(*sample);
    }
}
void ShiftToDeda(agc_t*, int)
{
} // The AGS DEDA is not part of the Block II AGC.
void BacktraceAdd(agc_t*, int)
{
}
void UnblockSocket(int)
{
}

namespace apollo
{
struct RopeComputer::State
{
    agc_t cpu{};
};
namespace
{
// All execution-affecting CPU fields, excluding immutable rope and host pointer.
template <class A> void cpu_fields(A& a, agc_t& cpu)
{
    a(cpu.CycleCounter);
    checkpoint::array(a, cpu.Erasable);
    checkpoint::array(a, cpu.InputChannel);
    a(cpu.OutputChannel7);
    checkpoint::array(a, cpu.OutputChannel10);
    a(cpu.IndexValue);
    checkpoint::array(a, cpu.InterruptRequests);
    auto flag = [&a](unsigned value, unsigned max)
    {
        a(value);
        if (value > max)
            throw std::runtime_error("Invalid CPU flag in checkpoint.");
        return value;
    };
    cpu.ExtraCode = flag(cpu.ExtraCode, 1);
    cpu.AllowInterrupt = flag(cpu.AllowInterrupt, 1);
    cpu.InIsr = flag(cpu.InIsr, 1);
    cpu.SubstituteInstruction = flag(cpu.SubstituteInstruction, 1);
    cpu.PendFlag = flag(cpu.PendFlag, 1);
    cpu.PendDelay = flag(cpu.PendDelay, 7);
    cpu.ExtraDelay = flag(cpu.ExtraDelay, 7);
    cpu.DownruptTimeValid = flag(cpu.DownruptTimeValid, 1);
    cpu.NightWatchman = flag(cpu.NightWatchman, 1);
    cpu.NightWatchmanTripped = flag(cpu.NightWatchmanTripped, 1);
    cpu.RuptLock = flag(cpu.RuptLock, 1);
    cpu.NoRupt = flag(cpu.NoRupt, 1);
    cpu.TCTrap = flag(cpu.TCTrap, 1);
    cpu.NoTC = flag(cpu.NoTC, 1);
    cpu.Standby = flag(cpu.Standby, 1);
    cpu.SbyPressed = flag(cpu.SbyPressed, 1);
    cpu.SbyStillPressed = flag(cpu.SbyStillPressed, 1);
    cpu.ParityFail = flag(cpu.ParityFail, 1);
    cpu.CheckParity = flag(cpu.CheckParity, 1);
    cpu.RestartLight = flag(cpu.RestartLight, 1);
    cpu.TookBZF = flag(cpu.TookBZF, 1);
    cpu.TookBZMF = flag(cpu.TookBZMF, 1);
    cpu.GeneratedWarning = flag(cpu.GeneratedWarning, 1);
    cpu.Trap31A = flag(cpu.Trap31A, 1);
    cpu.Trap31B = flag(cpu.Trap31B, 1);
    cpu.Trap32 = flag(cpu.Trap32, 1);
    cpu.RadarGateCounter = flag(cpu.RadarGateCounter, 15);
    a(cpu.WarningFilter);
    a(cpu.DownruptTime);
    a(cpu.Downlink);
    a(cpu.NextZ);
    a(cpu.ScalerCounter);
    a(cpu.ChannelRoutineCount);
    a(cpu.DskyTimer);
    a(cpu.DskyFlash);
    a(cpu.DskyChannel163);
}
std::uint64_t rope_identity(const agc_t& cpu)
{
    checkpoint::Writer writer;
    checkpoint::array(writer, cpu.Fixed);
    checkpoint::array(writer, cpu.Parities);
    return checkpoint::checksum(writer.bytes);
}
} // namespace
void RopeComputer::write_checkpoint(checkpoint::Writer& writer) const
{
    writer(rope_identity(state_->cpu));
    auto cpu = state_->cpu;
    cpu_fields(writer, cpu);
    auto peripheral = capture_rope_peripherals();
    peripheral.fields(writer);
    writer(remainder_);
    writer(static_cast<std::uint32_t>(counters_.size()));
    for (const auto& [address, type] : counters_)
    {
        writer(address);
        writer(type);
    }
    writer(static_cast<std::uint32_t>(radar_load_));
    writer(radar_phase_);
    writer(radar_pulses_);
}
void RopeComputer::read_checkpoint(checkpoint::Reader& reader, bool includes_radar)
{
    std::uint64_t identity{};
    reader(identity);
    if (identity != rope_identity(state_->cpu))
        throw std::runtime_error("Checkpoint rope does not match.");
    auto candidate = std::make_unique<State>(*state_);
    cpu_fields(reader, candidate->cpu);
    RopePeripheralState peripheral;
    peripheral.fields(reader);
    peripheral.validate();
    unsigned remainder{};
    std::uint32_t count{};
    reader(remainder);
    reader(count);
    if (remainder >= 1200 || count > 65536)
        throw std::runtime_error("Invalid checkpoint timing or queue.");
    std::deque<std::pair<unsigned, unsigned>> counters;
    for (std::uint32_t i = 0; i < count; ++i)
    {
        unsigned address{}, type{};
        reader(address);
        reader(type);
        if (address < 032 || address > 060 || (type > 6 && type != 021 && type != 023))
            throw std::runtime_error("Invalid checkpoint counter.");
        counters.emplace_back(address, type);
    }
    std::uint32_t radar_load{};
    unsigned radar_phase{};
    std::uint64_t radar_pulses{};
    if (includes_radar)
    {
        reader(radar_load);
        reader(radar_phase);
        reader(radar_pulses);
    }
    if (radar_load > 1 || radar_phase >= 20 ||
        (command_module_ && (radar_load || radar_phase || radar_pulses)))
        throw std::runtime_error("Invalid radar workload state.");
    if (reader.offset != reader.bytes.size())
        throw std::runtime_error("Trailing checkpoint data.");
    state_ = std::move(candidate);
    restore_rope_peripherals(peripheral);
    remainder_ = remainder;
    counters_ = std::move(counters);
    radar_load_ = radar_load != 0;
    radar_phase_ = radar_phase;
    radar_pulses_ = radar_pulses;
}

RopeComputer::RopeComputer(std::function<void(ChannelWord)> output)
    : state_(std::make_unique<State>()), output_(std::move(output))
{
}
RopeComputer::~RopeComputer() = default;
void RopeComputer::boot(const std::filesystem::path& rope, bool command_module)
{
    if (std::filesystem::file_size(rope) != 36 * 02000 * 2)
        throw std::runtime_error("Expected a complete 36-bank rope image.");
    auto candidate = std::make_unique<State>();
    if (agc_engine_init(&candidate->cpu, rope.string().c_str(), nullptr, 0) != 0)
        throw std::runtime_error("Unable to initialize the AGC rope.");
    reset_rope_peripherals();
    CmOrLm = command_module ? 1 : 0;
    InhibitAlarms = 0;
    candidate->cpu.agc_clientdata = this;
    state_ = std::move(candidate);
    remainder_ = 0;
    ideal_radar_word_.reset();
    counters_.clear();
    command_module_ = command_module;
    radar_load_ = false;
    radar_phase_ = 0;
    radar_pulses_ = 0;
}
void RopeComputer::tick()
{
    // The 1.024 MHz oscillator is divided by twelve; preserve fractional cycles.
    remainder_ += 1024000;
    const auto count = remainder_ / 1200;
    remainder_ %= 1200;
    for (unsigned i = 0; i < count; ++i)
        agc_engine(&state_->cpu);
}
std::uint64_t RopeComputer::cycles() const
{
    return state_->cpu.CycleCounter;
}
void RopeComputer::emit(ChannelWord word)
{
    if (output_)
        output_(word);
}
bool RopeComputer::input(unsigned channel, unsigned value, unsigned mask)
{
    auto& cpu = state_->cpu;
    if (channel > 0177 || value > 077777 || mask > 077777)
        throw std::invalid_argument("Invalid input channel, value or mask.");
    if (channel == 0173)
    {
        auto& word = cpu.Erasable[0][RegINLINK];
        word = static_cast<int16_t>((word & ~mask) | (value & mask));
        cpu.InterruptRequests[7] = 1;
        return true;
    }
    if (channel >= 0166 && channel <= 0170)
    {
        int* axes[] = {&LastRhcPitch, &LastRhcYaw, &LastRhcRoll};
        auto& word = *axes[channel - 0166];
        word = (word & ~mask) | (value & mask);
        emit({channel, static_cast<unsigned>(word)});
        return false;
    }
    const auto word = (static_cast<unsigned>(ReadIO(&cpu, channel)) & ~mask) | (value & mask);
    if (channel == 033)
        cpu.InputChannel[channel] = static_cast<int16_t>(word);
    else
        WriteIO(&cpu, channel, word);
    if (channel == 015 || (channel == 016 && (word & 0177)))
    {
        cpu.InterruptRequests[channel == 015 ? 5 : 6] = 1;
        return true;
    }
    return false;
}
void RopeComputer::increment(unsigned address, unsigned type)
{
    if (address < 032 || address > 060 || (type > 6 && type != 021 && type != 023))
        throw std::invalid_argument("Unsupported AGC counter or increment type.");
    if (counters_.size() >= 65536)
        throw std::overflow_error("AGC counter queue is full.");
    counters_.emplace_back(address, type);
}
void RopeComputer::set_ideal_radar(std::optional<double> range_m)
{
    if (command_module_)
        throw std::logic_error("Landing radar requires Luminary.");
    ideal_radar_word_.reset();
    // From Luminary HSCAL and LRSCK: 0.3288792 m/count; high range
    // uses five times that quantum. Range/velocity good discretes are active low.
    unsigned flags = 000020u | 000200u | 000400u;
    if (range_m && std::isfinite(*range_m) && *range_m >= 0)
    {
        const bool high = *range_m >= 756.42;
        const double counts = *range_m / (0.3288792 * (high ? 5 : 1));
        if (counts <= 32767.0)
        {
            ideal_radar_word_ = static_cast<unsigned>(std::lround(counts));
            flags = 000200u | (high ? 000400u : 0u);
        }
    }
    input(033, flags, 000620u);
}
std::optional<unsigned> RopeComputer::radar_sample(unsigned selector) const
{
    // Only LRALT is modeled. Never substitute range for a Doppler or RR word.
    return selector == 7 ? ideal_radar_word_ : std::nullopt;
}
void RopeComputer::set_radar_load(bool enabled)
{
    if (command_module_)
        throw std::logic_error("Radar workload requires Luminary.");
    radar_load_ = enabled;
}
bool RopeComputer::service_counter()
{
    // Synthetic asynchronous resolver load: 12,800 counter pulses per second
    // at 85,333 1/3 machine cycles/s. Alternate the two radar axes and
    // increment/decrement directions; this is not a recorded radar waveform.
    if (radar_load_)
    {
        radar_phase_ += 3;
        if (radar_phase_ >= 20)
        {
            radar_phase_ -= 20;
            const unsigned axis = static_cast<unsigned>(radar_pulses_ % 4);
            UnprogrammedIncrement(&state_->cpu, 035 + (axis & 1), axis < 2 ? 1 : 3);
            ++radar_pulses_;
            return true;
        }
    }
    if (counters_.empty())
        return false;
    const auto [address, type] = counters_.front();
    counters_.pop_front();
    UnprogrammedIncrement(&state_->cpu, address, type);
    return true;
}
unsigned RopeComputer::erasable(unsigned address) const
{
    if (address >= 04000)
        throw std::out_of_range("Invalid erasable address.");
    return static_cast<std::uint16_t>(state_->cpu.Erasable[address >> 8][address & 0377]);
}
void RopeComputer::save(const std::filesystem::path& path) const
{
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    for (unsigned address = 0; address < 04000; ++address)
    {
        const auto word = erasable(address);
        out.put(static_cast<char>(word >> 8));
        out.put(static_cast<char>(word & 255));
    }
    if (!out)
        throw std::runtime_error("Unable to save erasable memory.");
}
void RopeComputer::load(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    std::array<unsigned, 04000> words{};
    for (auto& word : words)
    {
        const int hi = in.get(), lo = in.get();
        if (hi < 0 || lo < 0)
            throw std::runtime_error("Incomplete erasable image.");
        word = static_cast<unsigned>(hi * 256 + lo);
    }
    if (in.peek() != std::char_traits<char>::eof())
        throw std::runtime_error("Unexpected trailing data.");
    // Preserve all storage bits, including overflow and negative zero.
    for (unsigned address = 0; address < words.size(); ++address)
        state_->cpu.Erasable[address >> 8][address & 0377] = static_cast<int16_t>(words[address]);
}
void RopeComputer::load_imu_ground(const std::filesystem::path& path)
{
    const auto words = read_imu_ground_load(path);
    for (const auto& [address, value] : words)
        state_->cpu.Erasable[address / 0400][address % 0400] = static_cast<std::int16_t>(value);
}
void RopeComputer::load_nassp(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw std::runtime_error("Cannot open NASSP snapshot.");
    const std::string text{std::istreambuf_iterator<char>(input), {}};
    load_nassp_text(text);
}
void RopeComputer::load_nassp_text(std::string_view text)
{
    auto image = parse_nassp_snapshot(text);
    auto& c = image.cpu;
    std::memcpy(c.Fixed, state_->cpu.Fixed, sizeof c.Fixed);
    std::memcpy(c.Parities, state_->cpu.Parities, sizeof c.Parities);
    c.CheckParity = state_->cpu.CheckParity;
    c.agc_clientdata = this;
    auto candidate = std::make_unique<State>();
    candidate->cpu = c;
    state_ = std::move(candidate);
    reset_rope_peripherals();
    counters_.clear();
    remainder_ = 0;
    ideal_radar_word_.reset();
    radar_load_ = false;
    radar_phase_ = 0;
    radar_pulses_ = 0;
    for (unsigned ch = 0; ch < image.outputs.size(); ++ch)
        if (ch != 010 && ch != 0163 && image.outputs[ch])
            emit({ch, image.outputs[ch]});
    for (auto relay : c.OutputChannel10)
        if (relay)
            emit({010, static_cast<unsigned>(relay) & 077777u});
    emit({0163, c.DskyChannel163});
}

} // namespace apollo
