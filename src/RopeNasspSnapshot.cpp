#include "RopeNasspSnapshot.h"
#include <bit>
#include <charconv>
#include <fstream>
#include <limits>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
namespace apollo
{
namespace
{
std::uint64_t number(std::string_view s, int base, std::uint64_t limit)
{
    std::uint64_t value{};
    const auto [end, ec] = std::from_chars(s.data(), s.data() + s.size(), value, base);
    if (s.empty() || ec != std::errc{} || end != s.data() + s.size() || value > limit)
        throw std::runtime_error("Invalid input number: " + std::string(s));
    return value;
}
std::int16_t storage_word(std::uint64_t value)
{
    if (value > 0xffffu && value < 0xffff8000u)
        throw std::runtime_error("Invalid sign-extended word.");
    return std::bit_cast<std::int16_t>(static_cast<std::uint16_t>(value));
}
void decode_state(agc_t& c, std::uint32_t s)
{
    // NASSP ApolloGuidance::LoadState bit layout, as documented in the
    // upstream GPL apollo-c NASSP replay utility. Skip host-only flags.
    unsigned b = 2;
    auto bit = [&] { return (s >> b++) & 1u; };
    c.ExtraCode = bit();
    c.AllowInterrupt = bit();
    c.InIsr = bit();
    c.SubstituteInstruction = bit();
    c.PendFlag = bit();
    c.PendDelay = (s >> b) & 7u;
    b += 3;
    c.ExtraDelay = (s >> b) & 7u;
    b += 3;
    c.DownruptTimeValid = bit();
    ++b;
    c.NightWatchman = bit();
    c.RuptLock = bit();
    c.NoRupt = bit();
    c.TCTrap = bit();
    c.NoTC = bit();
    c.Standby = bit();
    c.SbyPressed = bit();
    c.SbyStillPressed = bit();
    c.ParityFail = bit();
    ++b;
    c.NightWatchmanTripped = bit();
    c.GeneratedWarning = bit();
    c.TookBZF = bit();
    c.TookBZMF = bit();
    c.Trap31A = bit();
    c.Trap31B = bit();
    c.Trap32 = bit();
}
} // namespace
NasspSnapshot read_nassp_snapshot(const std::filesystem::path& path)
{
    std::ifstream in(path);
    if (!in)
        throw std::runtime_error("Cannot open NASSP snapshot.");
    const std::string text{std::istreambuf_iterator<char>(in), {}};
    return parse_nassp_snapshot(text);
}
NasspSnapshot parse_nassp_snapshot(std::string_view text)
{
    if (text.size() > 128 * 1024)
        throw std::runtime_error("NASSP snapshot too large.");
    std::istringstream in{std::string(text)};
    NasspSnapshot image;
    auto& c = image.cpu;
    bool active = false, complete = false;
    std::set<std::string> seen;
    unsigned memory_words = 0;
    for (std::string line; std::getline(in, line);)
    {
        std::istringstream record(line);
        std::string key, text, extra;
        if (!(record >> key) || key.starts_with('#'))
            continue;
        if (key == "AGC_BEGIN")
        {
            if (active || complete || (record >> extra))
                throw std::runtime_error("Expected one AGC block.");
            active = true;
            continue;
        }
        if (key == "AGC_END")
        {
            if (!active || (record >> extra))
                throw std::runtime_error("Unexpected AGC_END.");
            active = false;
            complete = true;
            continue;
        }
        if (!active)
            continue;
        if (!(record >> text) || (record >> extra) || !seen.insert(key).second)
            throw std::runtime_error("Invalid or duplicate NASSP record: " + key);
        auto dec = [&](std::uint64_t max = 0xffffffffu) { return number(text, 10, max); };
        auto index = [&](std::string_view prefix, int base, unsigned max)
        {
            return static_cast<unsigned>(
                number(std::string_view(key).substr(prefix.size()), base, max));
        };
        if (key.starts_with("EMEM"))
        {
            if (key.size() != 8)
                throw std::runtime_error("Invalid EMEM address width.");
            const auto a = index("EMEM", 8, 03777);
            c.Erasable[a / 0400][a % 0400] = storage_word(number(text, 8, 0xffffffffu));
            ++memory_words;
        }
        else if (key.starts_with("VICHAN"))
            c.InputChannel[index("VICHAN", 10, NUM_CHANNELS - 1)] =
                static_cast<std::int16_t>(dec(077777));
        else if (key.starts_with("V10CHAN"))
            c.OutputChannel10[index("V10CHAN", 10, 15)] = static_cast<std::int16_t>(dec(077777));
        else if (key.starts_with("VINT"))
        {
            const auto a = index("VINT", 10, NUM_INTERRUPT_TYPES);
            c.InterruptRequests[a] =
                static_cast<std::int8_t>(dec(a == 0 ? NUM_INTERRUPT_TYPES : 1));
        }
        else if (key.starts_with("OCHAN"))
            image.outputs[index("OCHAN", 10, 255)] = static_cast<unsigned>(dec(077777));
        else if (key == "STATE")
            decode_state(c, static_cast<std::uint32_t>(dec()));
        else if (key == "STATE2")
            c.RadarGateCounter = static_cast<unsigned>(dec() & 017u);
        else if (key == "VOC7")
            c.OutputChannel7 = static_cast<std::int16_t>(dec(077777));
        else if (key == "IDXV")
            c.IndexValue = storage_word(dec());
        else if (key == "NEXTZ")
            c.NextZ = static_cast<int>(dec(07777));
        else if (key == "SCALERCOUNTER")
            c.ScalerCounter = static_cast<int>(dec(79));
        else if (key == "CRCOUNT")
            c.ChannelRoutineCount = static_cast<int>(dec(017777));
        else if (key == "WARNINGFILTER")
            c.WarningFilter = static_cast<std::uint32_t>(dec());
        else if (key == "CYCLECOUNTER")
            c.CycleCounter = dec(std::numeric_limits<std::uint64_t>::max() - 2000);
        else if (key == "DSKYCHANNEL163")
            c.DskyChannel163 = static_cast<unsigned>(dec(077777));
        else if (key == "ONAME" || key == "PROGALARM" || key == "TRACKERALARM" ||
                 key == "GIMBALLOCKALARM")
        { /* Host metadata. */
        }
        else
            throw std::runtime_error("Unsupported NASSP record: " + key);
    }
    if (!complete || active || !memory_words || !seen.contains("STATE") ||
        !seen.contains("CYCLECOUNTER") || !seen.contains("EMEM0005"))
        throw std::runtime_error("Missing required NASSP CPU state.");
    // The file omits the exact pending downrupt deadline. Use a deterministic
    // 20 ms deadline, not a claimed exact resume.
    if (c.DownruptTimeValid)
        c.DownruptTime = c.CycleCounter + 1707;
    return image;
}
std::vector<std::pair<unsigned, unsigned>> read_imu_ground_load(const std::filesystem::path& path)
{
    std::ifstream in(path);
    if (!in)
        throw std::runtime_error("Cannot open IMU ground load.");
    std::vector<std::pair<unsigned, unsigned>> words;
    std::set<unsigned> seen;
    for (std::string line; std::getline(in, line);)
    {
        if (const auto comment = line.find('#'); comment != line.npos)
            line.resize(comment);
        std::istringstream record(line);
        std::string address, value, extra;
        if (!(record >> address))
            continue;
        if (!(record >> value) || (record >> extra))
            throw std::runtime_error("Expected octal address and word.");
        const auto a = static_cast<unsigned>(number(address, 8, 03777));
        const auto v = static_cast<unsigned>(number(value, 8, 077777));
        if (a < 02000 || !seen.insert(a).second)
            throw std::runtime_error("Invalid or duplicate ground-load address.");
        words.emplace_back(a, v);
    }
    if (!seen.contains(03400))
        throw std::runtime_error("IMU calculation entry 03400 is absent.");
    return words;
}
} // namespace apollo
