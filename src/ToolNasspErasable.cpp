// Converts NASSP AGC memory records into a portable, big-endian erasable image.
#include <array>
#include <charconv>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
namespace
{
using Image = std::array<std::uint16_t, 2048>;
std::string_view trim(std::string_view s)
{
    constexpr std::string_view space = " \t\r\n\f\v";
    const auto first = s.find_first_not_of(space);
    if (first == s.npos)
        return {};
    return s.substr(first, s.find_last_not_of(space) - first + 1);
}
std::uint32_t octal(std::string_view s)
{
    std::uint32_t n{};
    const auto [end, ec] = std::from_chars(s.data(), s.data() + s.size(), n, 8);
    if (ec != std::errc{} || end != s.data() + s.size())
        throw std::runtime_error("Invalid octal value");
    return n;
}
Image convert(std::istream& in)
{
    Image words{};
    std::array<bool, 2048> seen{};
    bool active = false, complete = false, any = false;
    for (std::string line; std::getline(in, line);)
    {
        const auto s = trim(line);
        if (s == "AGC_BEGIN")
        {
            if (active || complete)
                throw std::runtime_error("Expected exactly one AGC block");
            active = true;
        }
        else if (s == "AGC_END")
        {
            if (!active)
                throw std::runtime_error("Unexpected AGC_END");
            active = false;
            complete = true;
        }
        else if (active && s.starts_with("EMEM"))
        {
            if (s.size() < 10 || (s[8] != ' ' && s[8] != '\t'))
                throw std::runtime_error("Invalid EMEM record");
            const auto address = octal(s.substr(4, 4));
            auto value = octal(trim(s.substr(8)));
            if (value >= 0xffff8000u)
                value &= 0xffffu;
            if (address >= words.size() || value > 0xffffu || seen[address])
                throw std::runtime_error("Invalid or duplicate EMEM word");
            seen[address] = true;
            any = true;
            words[address] = static_cast<std::uint16_t>(value);
        }
    }
    if (active || !complete || !any)
        throw std::runtime_error("Missing or incomplete AGC memory block");
    return words;
}
} // namespace
int main(int argc, char** argv)
{
    try
    {
        if (argc != 3)
        {
            std::cerr << "Usage: nassp_erasable INPUT OUTPUT\n";
            return 2;
        }
        std::ifstream in(argv[1]);
        if (!in)
            throw std::runtime_error("Cannot open input");
        const auto words = convert(in);
        std::ofstream out(argv[2], std::ios::binary | std::ios::trunc);
        for (auto word : words)
        {
            const char bytes[]{static_cast<char>(word >> 8), static_cast<char>(word & 255)};
            out.write(bytes, 2);
        }
        if (!out)
            throw std::runtime_error("Cannot write image");
        std::cout << "Wrote 4096 bytes of erasable storage only.\n";
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
