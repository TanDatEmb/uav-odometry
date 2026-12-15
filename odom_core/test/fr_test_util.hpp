// Shared helpers for FlightRecorder M16 tests (temp dir, boot header, MCAP message reader).
#pragma once
#include <unistd.h>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "odom_core/log/flight_recorder.hpp"

namespace fr_util
{
using namespace uav_odom::log;

inline BootHeader valid_hdr()
{
  BootHeader h{};
  h.git_commit = "deadbeef";
  h.build_flags = "-O2 -fno-exceptions";
  h.cpu_arch = "x86_64";
  h.airframe_id = "quad_x_500";
  h.lidar_serial = "MID360S_001";
  h.c_body_l_m = {0.0, 0.0, -0.05};
  h.r_body_m = 0.45;
  h.extrinsics_sha256 = "def456";
  h.m15_config_sha256 = "ghi789";
  h.px4_config_sha256 = "jkl012";
  h.origin_gamma_mps2 = 9.7867;
  return h;
}

class TmpDir
{
public:
  explicit TmpDir(const std::string & tag)
  {
    path_ =
      std::filesystem::temp_directory_path() / ("wp07_m16_" + tag + "_" + std::to_string(getpid()));
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }
  ~TmpDir() { std::filesystem::remove_all(path_); }
  [[nodiscard]] const std::filesystem::path & path() const noexcept { return path_; }

private:
  std::filesystem::path path_;
};

inline std::uint64_t u64_le(const std::uint8_t * ptr)
{
  std::uint64_t val = 0U;
  for (std::size_t idx = 0U; idx < 8U; ++idx) {
    val |= static_cast<std::uint64_t>(ptr[idx]) << (8U * idx);
  }
  return val;
}

inline std::uint16_t u16_le(const std::uint8_t * ptr)
{
  return static_cast<std::uint16_t>(ptr[0]) | (static_cast<std::uint16_t>(ptr[1]) << 8U);
}

struct MsgRec
{
  std::uint16_t channel{0U};
  std::int64_t log_time_ns{0};
  std::vector<std::uint8_t> payload{};
};

inline std::vector<MsgRec> read_mcap_msgs(const std::filesystem::path & p)
{
  std::ifstream in(p, std::ios::binary);
  std::vector<std::uint8_t> raw{
    std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  std::vector<MsgRec> out;
  std::size_t off = 8U;
  while (off + 9U <= raw.size()) {
    const std::uint8_t op = raw[off];
    const std::uint64_t len = u64_le(&raw[off + 1U]);
    off += 9U;
    if (off + len > raw.size()) {
      break;
    }
    if (op == 0x05U && len >= 22U) {
      MsgRec m{};
      m.channel = u16_le(&raw[off]);
      m.log_time_ns = static_cast<std::int64_t>(u64_le(&raw[off + 6U]));
      m.payload.assign(
        raw.begin() + static_cast<std::ptrdiff_t>(off + 22U),
        raw.begin() + static_cast<std::ptrdiff_t>(off + len));
      out.push_back(std::move(m));
    }
    off += len;
  }
  return out;
}
}  // namespace fr_util
