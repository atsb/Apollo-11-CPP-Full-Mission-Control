#pragma once
#include "RopeAgcEngine.h"
#include <array>
#include <filesystem>
#include <string_view>
#include <vector>
#include <utility>
namespace apollo
{
struct NasspSnapshot
{
    agc_t cpu{};
    std::array<unsigned, 256> outputs{};
};
NasspSnapshot parse_nassp_snapshot(std::string_view text);
NasspSnapshot read_nassp_snapshot(const std::filesystem::path& path);
std::vector<std::pair<unsigned, unsigned>> read_imu_ground_load(const std::filesystem::path& path);
} // namespace apollo
