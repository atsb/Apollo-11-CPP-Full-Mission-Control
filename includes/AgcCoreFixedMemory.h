#pragma once

#include <array>
#include <cstdint>
#include <filesystem>

namespace apollo::agc
{
class FixedMemory
{
  public:
    static constexpr unsigned words_per_bank = 02000;
    static constexpr unsigned banks = 044;
    using Image = std::array<std::uint16_t, banks * words_per_bank>;

    void load(const std::filesystem::path& path);
    std::uint16_t read(std::uint16_t complete_address, std::uint16_t superbank) const;
    const Image& image() const
    {
        return image_;
    }

  private:
    Image image_{};
};

FixedMemory& fixed_memory();
} // namespace apollo::agc
