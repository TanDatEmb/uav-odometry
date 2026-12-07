// Internal helpers for FlightRecorder: complete-or-nothing directory scans and oldest-first prune.
#include "log_dir_scan.hpp"

#include <algorithm>
#include <cstdlib>
#include <system_error>

namespace uav_odom::log
{
namespace fs = std::filesystem;
namespace
{
constexpr int kDecBase = 10;
void bump_next_index(const fs::path & file, const std::string & head, std::uint32_t & next_idx)
{
  const std::string stem = file.stem().string();
  if (stem.rfind(head, 0U) != 0U || stem.size() <= head.size()) {
    return;
  }
  char * end = nullptr;
  const auto val = std::strtoul(stem.c_str() + head.size(), &end, kDecBase);
  next_idx = (*end == '\0') ? std::max(next_idx, static_cast<std::uint32_t>(val) + 1U) : next_idx;
}
// Adds one directory entry to the totals. False means its metadata could not be read, so the
// whole listing is unusable: file_size() returns uintmax_t(-1) on error, which would look like a
// full quota and make pruning delete protected logs.
bool scan_entry(
  const fs::directory_entry & ent, const std::string & skip, FileVec * out,
  std::uint64_t & total) noexcept
{
  std::error_code ec;
  const bool is_file = ent.is_regular_file(ec);
  if (ec) {
    return false;
  }
  if (!is_file || ent.path().extension() != ".mcap") {
    return true;
  }
  const std::uintmax_t file_bytes = ent.file_size(ec);
  if (ec) {
    return false;
  }
  total += file_bytes;
  if (out == nullptr || ent.path().string() == skip) {
    return true;
  }
  const auto mtime = ent.last_write_time(ec);
  if (ec) {
    return false;
  }
  out->emplace_back(mtime, ent.path());
  return true;
}
}  // namespace
// Uses the non-throwing increment(ec): the core is built without exceptions, so a throw would terminate.
std::optional<std::uint64_t> scan_dir(
  const std::string & dir, const char * pfx, const std::string & skip, FileVec * out,
  std::uint32_t * next_idx) noexcept
{
  std::error_code ec;
  std::uint64_t total = 0U;
  const std::string head = (pfx != nullptr) ? (std::string(pfx) + "_") : "";
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    if (!scan_entry(*it, skip, out, total)) {
      return std::nullopt;
    }
    if (next_idx != nullptr) {
      bump_next_index(it->path(), head, *next_idx);
    }
  }
  return ec ? std::nullopt : std::optional<std::uint64_t>(total);
}
std::uint32_t prune_oldest(FileVec & files, std::uint64_t & total, std::uint64_t cap) noexcept
{
  if (cap == 0U || total < cap) {
    return 0U;
  }
  std::error_code ec;
  std::sort(files.begin(), files.end());
  std::uint32_t deleted = 0U;
  for (std::size_t idx = 0U; idx < files.size() && total >= cap; ++idx) {
    const auto file_bytes = fs::file_size(files[idx].second, ec);
    if (fs::remove(files[idx].second, ec)) {
      total -= std::min(total, static_cast<std::uint64_t>(file_bytes));
      ++deleted;
    }
  }
  return deleted;
}
}  // namespace uav_odom::log
