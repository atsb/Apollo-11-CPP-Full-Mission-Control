#pragma once

#include <bit>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace apollo::checkpoint
{
// Versioned, little-endian scalar encoding; never serialize pointers or padding.
struct Writer
{
    std::vector<std::uint8_t> bytes;
    template <class T>
    void operator()(T value)
        requires std::is_integral_v<T>
    {
        using U = std::make_unsigned_t<T>;
        const auto bits = static_cast<U>(value);
        for (unsigned i = 0; i < sizeof(T); ++i)
            bytes.push_back(static_cast<std::uint8_t>(bits >> (i * 8)));
    }
};
struct Reader
{
    const std::vector<std::uint8_t>& bytes;
    std::size_t offset{};
    template <class T>
    void operator()(T& value)
        requires std::is_integral_v<T>
    {
        if (bytes.size() - offset < sizeof(T))
            throw std::runtime_error("Truncated checkpoint.");
        using U = std::make_unsigned_t<T>;
        U bits{};
        for (unsigned i = 0; i < sizeof(T); ++i)
            bits |= static_cast<U>(static_cast<std::uint64_t>(bytes[offset++]) << (i * 8));
        value = std::bit_cast<T>(bits);
    }
};
template <class Archive, class T, std::size_t N> void array(Archive& a, T (&values)[N])
{
    for (auto& value : values)
    {
        if constexpr (std::is_array_v<T>)
            array(a, value);
        else
            a(value);
    }
}
inline std::uint64_t checksum(const std::vector<std::uint8_t>& bytes)
{
    std::uint64_t hash = 14695981039346656037ull;
    for (auto byte : bytes)
    {
        hash ^= byte;
        hash *= 1099511628211ull;
    }
    return hash;
}
inline void save_file(const std::filesystem::path& path, Writer& writer)
{
    writer(checksum(writer.bytes));
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    out.write(reinterpret_cast<const char*>(writer.bytes.data()),
              static_cast<std::streamsize>(writer.bytes.size()));
    if (!out)
        throw std::runtime_error("Unable to write checkpoint.");
}
inline std::vector<std::uint8_t> load_file(const std::filesystem::path& path)
{
    const auto size = std::filesystem::file_size(path);
    if (size < 8 || size > 1024 * 1024)
        throw std::runtime_error("Invalid checkpoint size.");
    std::ifstream in(path, std::ios::binary);
    std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(in)), {});
    if (bytes.size() != size)
        throw std::runtime_error("Unable to read checkpoint.");
    Reader tail{bytes, bytes.size() - 8};
    std::uint64_t expected{};
    tail(expected);
    bytes.resize(bytes.size() - 8);
    if (checksum(bytes) != expected)
        throw std::runtime_error("Checkpoint checksum mismatch.");
    return bytes;
}
} // namespace apollo::checkpoint
