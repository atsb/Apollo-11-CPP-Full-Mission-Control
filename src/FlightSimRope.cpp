#include "AgcCoreFixedMemory.h"

#include <fstream>
#include <stdexcept>

namespace apollo::agc
{
void FixedMemory::load(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
        throw std::runtime_error("Cannot open the fixed-memory image.");
    Image candidate{};
    std::array<unsigned char, 2 * words_per_bank> bytes{};
    for (unsigned file_bank = 0; file_bank < banks; ++file_bank)
    {
        if (!input.read(reinterpret_cast<char*>(bytes.data()), bytes.size()))
            throw std::runtime_error("Incomplete fixed-memory bank.");
        // Rope files store fixed-fixed banks 2 and 3 before switchable banks 0 and 1.
        const auto bank = file_bank < 4 ? file_bank ^ 2 : file_bank;
        for (unsigned i = 0; i < words_per_bank; ++i)
        {
            const unsigned stored = (static_cast<unsigned>(bytes[2 * i]) << 8) | bytes[2 * i + 1];
            candidate[bank * words_per_bank + i] = static_cast<std::uint16_t>(stored >> 1);
        }
    }
    if (input.peek() != std::char_traits<char>::eof() || input.bad())
        throw std::runtime_error("Unexpected data after the final fixed-memory bank.");
    image_ = candidate;
}

std::uint16_t FixedMemory::read(std::uint16_t address, std::uint16_t superbank) const
{
    unsigned bank = (address >> 10) & 037;
    if (bank >= 030 && (superbank & 0100))
        bank += 010;
    if (bank >= banks)
        return 0;
    return image_[bank * words_per_bank + (address & 01777)];
}

FixedMemory& fixed_memory()
{
    static FixedMemory memory;
    return memory;
}
} // namespace apollo::agc
