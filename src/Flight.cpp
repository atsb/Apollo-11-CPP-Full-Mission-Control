#include "Flight.h"
#include "RopeRopeComputer.h"
#include "RopeNasspSnapshot.h"
#include "AgcCoreState.h"
#include "AgcCoreChannels.h"
#include "AgcErasableMapAddressMap.h"
#include "AgcExecExec.h"
#include "AgcCoreFixedMemory.h"
#include "AgcIoService.h"
#include "AgcGuidanceGuidance.h"
#include "AgcLmLanding.h"
#include "FlightSimInternal.h"

#include <cctype>
#include <stdexcept>
#include <fstream>
#include <iterator>

namespace
{
apollo::FlightComputer* computer{};
}

// The executive and its erasable store represent one powered vehicle per process.
void flight_channel_output(std::uint16_t channel, std::uint16_t value)
{
    if (computer)
        computer->output({channel, value});
}

bool sim_host_downrupt_external()
{
    return false;
}
void sim_host_radar_read()
{
    // Radar counter inputs are latched when supplied by the host.
}

namespace apollo
{
FlightComputer::FlightComputer(const std::filesystem::path& directory) : data_directory_(directory)
{
    if (computer)
        throw std::logic_error("A flight computer is already powered on.");
    computer = this;
    try
    {
        boot(Vehicle::lunar_module);
    }
    catch (...)
    {
        computer = nullptr;
        throw;
    }
}
FlightComputer::~FlightComputer()
{
    computer = nullptr;
}

void FlightComputer::output(ChannelWord word)
{
    if (word.channel == 0255)
    {
        if (word.value == 015)
            ++thrust_drive_pulses_;
        if (word.value == 016)
            --thrust_drive_pulses_;
    }
    if (word.channel < channels_.size())
        channels_[word.channel] = word.value;
    display_.update(word);
    if (observer_)
        observer_(word);
}

void FlightComputer::boot(Vehicle model, const std::filesystem::path& pad)
{
    std::string text;
    if (!pad.empty())
    {
        std::ifstream input(pad, std::ios::binary);
        if (!input)
            throw std::runtime_error("Cannot open flight pad.");
        text.assign(std::istreambuf_iterator<char>(input), {});
        if (text.size() > 128 * 1024)
            throw std::runtime_error("Flight pad is too large.");
    }
    boot_native(model, std::move(text));
}
void FlightComputer::boot_native(Vehicle model, std::string pad_text, std::string snapshot_text)
{
    // A NASSP image resumes native software through GOPROG, not by
    // pretending that native code has an instruction pointer or raw stack.
    std::unique_ptr<NasspSnapshot> snapshot;
    if (!snapshot_text.empty())
    {
        if (model != Vehicle::lunar_module || !pad_text.empty())
            throw std::invalid_argument(
                "Native snapshot restart requires Luminary and no separate pad.");
        snapshot = std::make_unique<NasspSnapshot>(parse_nassp_snapshot(snapshot_text));
        if (snapshot->cpu.Standby || (snapshot->cpu.Erasable[0][RegZ] & 07777) == 04000)
            throw std::invalid_argument("Expected a running Luminary snapshot.");
        const auto& cpu = snapshot->cpu;
        auto raw = [&](unsigned a)
        { return static_cast<unsigned>(cpu.Erasable[a / 0400][a % 0400]) & 077777u; };
        // Only the two reviewed powered-flight restart layouts are supported.
        // A variable phase stores a rope return address, not a native job ID.
        const bool ascent = raw(01011) == 014 && raw(0761) == 025 && raw(03455) == 02022;
        const bool descent = raw(01011) == 077 && raw(0761) == 0402 && raw(03455) == 02076 &&
                             raw(01444) == 03032 && raw(01445) == 074067 && raw(01062) == 013000;
        if ((!ascent && !descent) || raw(0753) || raw(0755) || raw(0757) || raw(0763) ||
            raw(0765) != 3)
            throw std::invalid_argument(
                "Native snapshot restart layout is not supported; use rope mode.");
        for (unsigned g = 1; g <= 6; ++g)
            if ((raw(0752 + 2 * (g - 1)) ^ raw(0753 + 2 * (g - 1))) != 077777)
                throw std::invalid_argument("Snapshot restart phase complement is invalid.");
    }
    rope_.reset();
    events_.clear();
    pad_text_.clear();
    snapshot_text_.clear();
    internal_input_ = false;
    const bool lm = model == Vehicle::lunar_module;
    auto rope = data_directory_ / (lm ? "Luminary099.bin" : "Comanche055.bin");
    auto& memory = agc::fixed_memory();
    memory.load(rope);
    agc_power_on(lm ? AGC_VEHICLE_LM : AGC_VEHICLE_CSM);
    const bool pad_ok = pad_text.empty() || sim_pad_load_text(pad_text) == AGC_STATUS_OK;
    if (pad_ok)
        pad_text_ = std::move(pad_text);
    // Reject partially applied pad data and leave the vehicle in a normal cold boot.
    if (!pad_ok)
        agc_power_on(lm ? AGC_VEHICLE_LM : AGC_VEHICLE_CSM);
    agc_selfcheck_set_rope(memory.image().data(), agc::FixedMemory::banks);
    keys_.clear();
    next_key_ = release_pro_ = centiseconds_ = 0;
    channels_.fill(0);
    display_ = {};
    vehicle_ = model;
    sim_clock_init();
    if (sim_channels_init() != AGC_STATUS_OK)
        throw std::runtime_error("The flight program failed its channel initialization.");
    unsigned lrpos = 0;
    if (snapshot)
    {
        const auto& cpu = snapshot->cpu;
        auto raw = [&](unsigned addr)
        { return static_cast<unsigned>(cpu.Erasable[addr / 0400][addr % 0400]) & 077777u; };
        auto sp = [&](unsigned addr) -> agc_sp_t
        {
            const auto w = raw(addr);
            return static_cast<agc_sp_t>((w & 040000) ? -static_cast<int>(w ^ 077777)
                                                      : static_cast<int>(w));
        };
        agc_time_set_cs(((raw(RegTIME2) & 037777u) << 14) | (raw(RegTIME1) & 037777u));
        agc_erase_set_cdux(raw(RegCDUX));
        agc_erase_set_cduy(raw(RegCDUY));
        agc_erase_set_cduz(raw(RegCDUZ));
        agc_erase_set_cdut(raw(RegOPTY));
        agc_erase_set_cdus(raw(RegOPTX));
        agc_erase_set_pipax(sp(RegPIPAX));
        agc_erase_set_pipay(sp(RegPIPAY));
        agc_erase_set_pipaz(sp(RegPIPAZ));
        agc_erase_set_q_rhcctr(sp(RegRHCP));
        agc_erase_set_p_rhcctr(sp(RegRHCY));
        agc_erase_set_r_rhcctr(sp(RegRHCR));
        agc_erase_set_inlink(raw(RegINLINK));
        agc_erase_set_rnrad(raw(RegRNRAD));
        for (unsigned a = 074; a < 04000; ++a)
        {
            // The upstream NASSP adapter imports the named and raw erasables,
            // but not the central registers and active hardware timers.
            if (agc_erase_write_ecadr(static_cast<uint16_t>(a), static_cast<uint16_t>(raw(a))) !=
                AGC_STATUS_OK)
                throw std::runtime_error("Native snapshot rejected erasable address " +
                                         std::to_string(a));
        }
        // PHASE_TABLE_MAINTENANCE: CS TIME1 / TS TBASEn. The native
        // scheduler stores positive time; the image stores its complement.
        for (int g = 1; g <= 6; ++g)
            agc_phase_set_tbase_word(g,
                                     static_cast<uint16_t>((~raw(01053 + 2 * (g - 1))) & 037777u));
        auto& lm_state = agc_guid_state()->lm;
        lm_state.which =
            raw(03455) == 02022 ? AGC_LM_WHICH_POWERED_ASCENT : AGC_LM_WHICH_BRAKING_PHASE;
        lm_state.dispdex = sp(01163);
        lm_state.dvthrush = sp(01251);
        lm_state.dvcntr = sp(03515); // DVCNTR = TGO -1 (Luminary ERASABLE_ASSIGNMENTS).
        if (raw(0761) == 025)
        {
            // Noun 74 uses YAW and PITCH (DP, scale B0). These addresses
            // overlay other erasables, so import them only for P12.
            agc_lm_asc()->yaw = agc_dp_from_words({sp(02362), sp(02363)});
            agc_lm_asc()->pitch = agc_dp_from_words({sp(02364), sp(02365)});
        }
        if (raw(0761) == 0402)
        {
            // ASTNRETN+2: CAF ZERO / TS DISPDEX / CAF PRIO13 / FINDVAC ASTNRET.
            // The native continuation repeats PHASCHNG, then executes that sequence.
            agc_phase_set_priority(4, 013);
            const agc_phase_var_t v{
                AGC_RESTART_JOB, AGC_JOB_CLOKJOB_EVENT_TIMER_PROCEED, AGC_TASK_NONE, 013, false, 0};
            agc_phase_change_var(04024, &v);
        }
        // Latched keyboard words are not new keystrokes.
        for (unsigned ch : {015u, 016u, 030u, 031u, 032u, 033u})
        {
            const auto w = static_cast<uint16_t>(cpu.InputChannel[ch] & 077777u);
            if (agc_chan_set_input(static_cast<int>(ch), w) != AGC_STATUS_OK)
                throw std::runtime_error("Native snapshot rejected an input channel.");
        }
        lrpos = agc_erase_radmodes() & 040u;
    }
    if (agc_rupt_go() != AGC_STATUS_OK)
        throw std::runtime_error("The flight program failed its power-on sequence.");
    if (snapshot)
    {
        // STARTSUB samples channel 33, but a breaker-open landing radar
        // cannot report its antenna position. Keep the saved requested bit.
        agc_erase_set_radmodes(static_cast<uint16_t>((agc_erase_radmodes() & ~040u) | lrpos));
        snapshot_text_ = std::move(snapshot_text);
    }
    sim_channels_send_all();
    if (!pad_ok)
        throw std::runtime_error("Invalid flight pad; vehicle booted without pad data.");
}

void FlightComputer::boot_rope(Vehicle model)
{
    auto candidate = std::make_unique<RopeComputer>([this](ChannelWord word) { output(word); });
    candidate->boot(data_directory_ /
                        (model == Vehicle::lunar_module ? "Luminary099.bin" : "Comanche055.bin"),
                    model == Vehicle::command_module);
    rope_ = std::move(candidate);
    events_.clear();
    pad_text_.clear();
    snapshot_text_.clear();
    internal_input_ = false;
    vehicle_ = model;
    keys_.clear();
    next_key_ = release_pro_ = centiseconds_ = 0;
    channels_.fill(0);
    display_ = {};
}
void FlightComputer::set_ideal_radar(std::optional<double> range_m)
{
    if (!rope_)
        throw std::logic_error("Ideal radar feedback requires rope mode.");
    rope_->set_ideal_radar(range_m);
}
void FlightComputer::clear_ideal_radar()
{
    if (rope_)
        rope_->clear_ideal_radar();
}
void FlightComputer::set_radar_load(bool enabled)
{
    if (!rope_)
        throw std::logic_error("Radar workload requires Luminary rope mode.");
    rope_->set_radar_load(enabled);
}
bool FlightComputer::radar_load_enabled() const
{
    if (!rope_)
        throw std::logic_error("Radar workload requires rope mode.");
    return rope_->radar_load_enabled();
}
std::uint64_t FlightComputer::radar_pulses() const
{
    if (!rope_)
        throw std::logic_error("Radar workload requires rope mode.");
    return rope_->radar_pulses();
}
std::uint64_t FlightComputer::machine_cycles() const
{
    if (!rope_)
        throw std::logic_error("Machine cycles require rope mode.");
    return rope_->cycles();
}
unsigned FlightComputer::erasable(unsigned address) const
{
    if (!rope_)
        throw std::logic_error("Raw erasable memory requires rope mode.");
    return rope_->erasable(address);
}
void FlightComputer::save_erasable(const std::filesystem::path& path) const
{
    if (!rope_)
        throw std::logic_error("Raw erasable memory requires rope mode.");
    rope_->save(path);
}
void FlightComputer::load_erasable(const std::filesystem::path& path)
{
    if (!rope_)
        throw std::logic_error("Raw erasable memory requires rope mode.");
    rope_->load(path);
}

void FlightComputer::load_imu_ground(const std::filesystem::path& path)
{
    if (!rope_)
        throw std::logic_error("Ground-loaded instructions require rope mode.");
    rope_->load_imu_ground(path);
}
void FlightComputer::load_nassp(const std::filesystem::path& path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in)
        throw std::runtime_error("Cannot open NASSP snapshot.");
    const std::string text{std::istreambuf_iterator<char>(in), {}};
    load_nassp_text(text);
}
void FlightComputer::load_nassp_text(std::string_view text)
{
    if (text.empty())
        throw std::runtime_error("Empty NASSP snapshot.");
    if (!rope_)
    {
        boot_native(vehicle_, {}, std::string(text));
        return;
    }
    auto old_channels = channels_;
    auto old_display = display_;
    channels_.fill(0);
    display_ = {};
    try
    {
        rope_->load_nassp_text(text);
    }
    catch (...)
    {
        channels_ = old_channels;
        display_ = old_display;
        throw;
    }
    keys_.clear();
    next_key_ = release_pro_ = centiseconds_ = 0;
}
std::array<unsigned, 3> FlightComputer::alarms() const
{
    std::array<unsigned, 3> result{};
    for (unsigned i = 0; i < 3; ++i)
        result[i] = rope_ ? rope_->erasable(0375 + i) & 077777u
                          : static_cast<unsigned>(agc_erase_failreg(i)) & 077777u;
    return result;
}

void FlightComputer::save_checkpoint(const std::filesystem::path& path) const
{
    if (!rope_)
    {
        save_native_checkpoint(path);
        return;
    }
    checkpoint::Writer writer;
    writer(std::uint32_t{0x31434741}); // AGC1
    writer(std::uint32_t{2});
    writer(static_cast<std::uint32_t>(vehicle_));
    writer(centiseconds_);
    writer(next_key_);
    writer(release_pro_);
    writer(static_cast<std::uint32_t>(keys_.size()));
    for (auto key : keys_)
        writer(key);
    for (auto channel : channels_)
        writer(channel);
    for (auto digit : display_.digits_)
        writer(digit);
    for (auto sign : display_.signs_)
        writer(sign);
    writer(display_.indicators_);
    writer(display_.lamps_);
    rope_->write_checkpoint(writer);
    checkpoint::save_file(path, writer);
}
void FlightComputer::load_checkpoint(const std::filesystem::path& path)
{
    if (!rope_)
    {
        load_native_checkpoint(path);
        return;
    }
    const auto bytes = checkpoint::load_file(path);
    checkpoint::Reader reader{bytes};
    std::uint32_t magic{}, version{}, model{}, count{};
    std::uint64_t time{}, next{}, release{};
    reader(magic);
    reader(version);
    reader(model);
    if (magic != 0x31434741 || (version != 1 && version != 2) ||
        model != static_cast<std::uint32_t>(vehicle_))
        throw std::runtime_error("Unsupported checkpoint or wrong vehicle.");
    reader(time);
    reader(next);
    reader(release);
    reader(count);
    if (count > 128)
        throw std::runtime_error("Invalid keyboard queue.");
    std::deque<unsigned> keys;
    for (std::uint32_t i = 0; i < count; ++i)
    {
        unsigned key{};
        reader(key);
        if (key > 037)
            throw std::runtime_error("Invalid queued DSKY key.");
        keys.push_back(key);
    }
    decltype(channels_) channels{};
    Display display;
    for (auto& channel : channels)
        reader(channel);
    for (auto& digit : display.digits_)
        reader(digit);
    for (auto& sign : display.signs_)
    {
        reader(sign);
        if (sign > 3)
            throw std::runtime_error("Invalid DSKY sign.");
    }
    reader(display.indicators_);
    reader(display.lamps_);
    // Decode and validate all processor data before committing any host state.
    rope_->read_checkpoint(reader, version >= 2);
    centiseconds_ = time;
    next_key_ = next;
    release_pro_ = release;
    keys_ = std::move(keys);
    channels_ = channels;
    display_ = display;
}

void FlightComputer::enqueue(std::string_view sequence)
{
    if (sequence.size() + keys_.size() > 128)
        throw std::invalid_argument("Keyboard queue is full.");
    std::deque<unsigned> pending;
    for (unsigned char key : sequence)
        pending.push_back(key_code(static_cast<char>(std::toupper(key))));
    keys_.insert(keys_.end(), pending.begin(), pending.end());
    for (auto key : pending)
        record(EventKind::key, key);
}

bool FlightComputer::input(unsigned channel, unsigned value, unsigned mask)
{
    if (channel > 0177 || value > 077777 || mask > 077777)
        throw std::invalid_argument("Invalid AGC input channel or 15-bit word.");
    if (rope_)
        return rope_->input(channel, value, mask);
    const bool accepted =
        sim_input(static_cast<std::uint16_t>(channel), static_cast<std::uint16_t>(value),
                  static_cast<std::uint16_t>(mask));
    record(EventKind::input, channel, value, mask);
    return accepted;
}

void FlightComputer::increment_counter(unsigned address, unsigned type)
{
    if (rope_)
    {
        rope_->increment(address, type);
        return;
    }
    if (address > 0177 || type > 077777 ||
        sim_counter_increment(static_cast<std::uint16_t>(address),
                              static_cast<std::uint16_t>(type)) != AGC_STATUS_OK)
        throw std::invalid_argument("Unsupported AGC counter address or increment type.");
    record(EventKind::counter, address, type);
}

void FlightComputer::proceed(unsigned hold_centiseconds)
{
    if (hold_centiseconds == 0 || hold_centiseconds > 10000)
        throw std::invalid_argument("PRO hold must be 1 to 10000 centiseconds.");
    // Record the public action, not its internal channel write.
    if (rope_)
        input(032, 0, 020000);
    else
        sim_input(032, 0, 020000);
    record(EventKind::proceed, hold_centiseconds);
    release_pro_ = centiseconds_ + hold_centiseconds;
}

int FlightComputer::thrust_counter() const
{
    if (!rope_)
        return agc_erase_thrust();
    const auto w = rope_->erasable(055) & 077777u;
    return w & 040000u ? static_cast<int>(w) - 077777 : static_cast<int>(w);
}

void FlightComputer::step()
{
    const auto check_supported = [this]
    {
        if (rope_)
            return;
        sim_stats_t stats{};
        sim_clock_stats(&stats);
        if (stats.unsupported_job >= 0)
            throw std::runtime_error(
                "Native job " + std::to_string(stats.unsupported_job) +
                " is not implemented. Reboot or use rope mode with authentic ground-loaded data.");
    };
    check_supported();
    struct Guard
    {
        bool& flag;
        ~Guard()
        {
            flag = false;
        }
    } guard{internal_input_};
    internal_input_ = true;
    if (!keys_.empty() && centiseconds_ >= next_key_)
    {
        input(015, keys_.front(), 037);
        keys_.pop_front();
        next_key_ = centiseconds_ + 15;
    }
    if (release_pro_ && centiseconds_ >= release_pro_)
    {
        input(032, 020000, 020000);
        release_pro_ = 0;
    }
    if (rope_)
        rope_->tick();
    else
        sim_clock_tick();
    ++centiseconds_;
    check_supported();
}

void FlightComputer::record(EventKind kind, unsigned a, unsigned b, unsigned c)
{
    if (!rope_ && !internal_input_)
        events_.push_back({centiseconds_, kind, a, b, c});
}

void FlightComputer::save_native_checkpoint(const std::filesystem::path& path) const
{
    checkpoint::Writer writer;
    writer(std::uint32_t{0x314a4741}); // AGJ1: native input journal
    writer(std::uint32_t{2});
    writer(static_cast<std::uint32_t>(vehicle_));
    writer(centiseconds_);
    writer(static_cast<std::uint32_t>(pad_text_.size()));
    for (unsigned char ch : pad_text_)
        writer(ch);
    writer(static_cast<std::uint32_t>(snapshot_text_.size()));
    for (unsigned char ch : snapshot_text_)
        writer(ch);
    if (events_.size() > 40000 || centiseconds_ > 100000000 || pad_text_.size() > 128 * 1024)
        throw std::runtime_error("Native checkpoint journal exceeds its size limit.");
    writer(static_cast<std::uint32_t>(events_.size()));
    for (const auto& event : events_)
    {
        writer(event.time);
        writer(static_cast<std::uint8_t>(event.kind));
        writer(event.a);
        writer(event.b);
        writer(event.c);
    }
    checkpoint::save_file(path, writer);
}

void FlightComputer::load_native_checkpoint(const std::filesystem::path& path)
{
    const auto bytes = checkpoint::load_file(path);
    checkpoint::Reader reader{bytes};
    std::uint32_t magic{}, version{}, model{}, count{}, pad_size{};
    std::uint64_t time{};
    reader(magic);
    reader(version);
    reader(model);
    reader(time);
    reader(pad_size);
    if (magic != 0x314a4741 || (version != 1 && version != 2) ||
        model != static_cast<std::uint32_t>(vehicle_) || time > 100000000 || pad_size > 128 * 1024)
        throw std::runtime_error("Unsupported native checkpoint or wrong vehicle.");
    std::string pad(pad_size, '\0');
    for (char& ch : pad)
    {
        std::uint8_t byte{};
        reader(byte);
        ch = static_cast<char>(byte);
    }
    std::string snapshot;
    if (version >= 2)
    {
        std::uint32_t size{};
        reader(size);
        if (size > 128 * 1024)
            throw std::runtime_error("Invalid native snapshot size.");
        snapshot.resize(size);
        for (char& ch : snapshot)
        {
            std::uint8_t byte{};
            reader(byte);
            ch = static_cast<char>(byte);
        }
    }
    reader(count);
    if (count > 40000)
        throw std::runtime_error("Invalid native event count.");
    std::vector<Event> events;
    events.reserve(count);
    std::uint64_t previous{};
    for (std::uint32_t i = 0; i < count; ++i)
    {
        Event e{};
        std::uint8_t kind{};
        reader(e.time);
        reader(kind);
        reader(e.a);
        reader(e.b);
        reader(e.c);
        if (e.time < previous || e.time > time || kind > static_cast<unsigned>(EventKind::counter))
            throw std::runtime_error("Invalid native event sequence.");
        e.kind = static_cast<EventKind>(kind);
        previous = e.time;
        if ((e.kind == EventKind::key && (e.a > 037 || e.b || e.c)) ||
            (e.kind == EventKind::proceed && (!e.a || e.a > 10000 || e.b || e.c)) ||
            (e.kind == EventKind::input && (e.a > 0177 || e.b > 077777 || e.c > 077777)) ||
            (e.kind == EventKind::counter && (e.a > 0177 || e.b > 077777 || e.c)))
            throw std::runtime_error("Invalid native event argument.");
        events.push_back(e);
    }
    if (reader.offset != bytes.size())
        throw std::runtime_error("Unexpected native checkpoint bytes.");
    // Reconstruct typed state by deterministic execution from cold boot. No
    // process addresses, native ABI layouts or function pointers are stored.
    auto observer = std::move(observer_);
    observer_ = {};
    try
    {
        boot_native(vehicle_, std::move(pad), std::move(snapshot));
        for (const auto& e : events)
        {
            while (centiseconds_ < e.time)
                step();
            switch (e.kind)
            {
            case EventKind::key:
                if (keys_.size() >= 128)
                    throw std::runtime_error("Invalid replay queue.");
                keys_.push_back(e.a);
                record(e.kind, e.a);
                break;
            case EventKind::proceed:
                proceed(e.a);
                break;
            case EventKind::input:
                input(e.a, e.b, e.c);
                break;
            case EventKind::counter:
                increment_counter(e.a, e.b);
                break;
            }
        }
        while (centiseconds_ < time)
            step();
    }
    catch (...)
    {
        observer_ = std::move(observer);
        throw;
    }
    observer_ = std::move(observer);
}

} // namespace apollo
