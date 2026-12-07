// Internal helpers for FlightRecorder: complete-or-nothing directory scans and oldest-first prune.
#pragma once
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace uav_odom::log
{
using FileVec = std::vector<std::pair<std::filesystem::file_time_type, std::filesystem::path>>;
// Total .mcap bytes in dir, or nullopt when the directory or any entry cannot be read completely.
// Files other than `skip` are appended to `out`; `next_idx` is raised past any <pfx>_NNNN.mcap.
std::optional<std::uint64_t> scan_dir(
  const std::string & dir, const char * pfx, const std::string & skip, FileVec * out,
  std::uint32_t * next_idx = nullptr) noexcept;
// Removes the oldest files until total < cap; returns how many were deleted. cap == 0 disables.
std::uint32_t prune_oldest(FileVec & files, std::uint64_t & total, std::uint64_t cap) noexcept;
}  // namespace uav_odom::log
