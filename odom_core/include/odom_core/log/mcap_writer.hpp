// Pure C++17 MCAP v0 writer and Boot Header contract for M16 FlightRecorder.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

#include "odom_core/types/result.hpp"

namespace uav_odom::log
{

struct BootHeader
{
  static constexpr double kUnset = std::numeric_limits<double>::quiet_NaN();
  std::string git_commit{}, build_flags{}, cpu_arch{}, airframe_id{}, lidar_serial{},
    extrinsics_sha256{}, m15_config_sha256{}, px4_config_sha256{};
  // ADR-0007: ball centre in {L} and radius, no default: NaN until the caller sets them.
  std::array<double, 3> c_body_l_m{kUnset, kUnset, kUnset};
  double r_body_m{kUnset};
  bool git_dirty{false};
  double origin_lat_deg{0.0}, origin_alt_m{0.0}, origin_gamma_mps2{0.0};
  [[nodiscard]] bool is_valid() const noexcept;
};

struct McapChannelDef
{
  std::uint16_t id{0U};
  const char * topic{""};
  const char * encoding{"raw"};
};

struct IncidentMeta
{
  std::uint16_t reason_code{0U};
  std::int64_t trigger_ns{0};
};

class McapWriter
{
public:
  McapWriter() noexcept = default;
  ~McapWriter() noexcept;
  McapWriter(const McapWriter &) = delete;
  McapWriter & operator=(const McapWriter &) = delete;

  [[nodiscard]] types::ErrorCode open(
    const std::string & path, const BootHeader & header, const McapChannelDef * channels,
    std::size_t channel_count, const IncidentMeta * incident = nullptr) noexcept;

  [[nodiscard]] bool write_message(
    std::uint16_t channel_id, std::uint32_t seq, std::int64_t log_time_ns, const void * data,
    std::size_t len) noexcept;

  [[nodiscard]] bool fsync() noexcept;
  [[nodiscard]] bool close() noexcept;

  [[nodiscard]] bool is_open() const noexcept { return fd_ >= 0; }
  [[nodiscard]] std::uint64_t bytes_written() const noexcept { return bytes_written_; }

private:
  int fd_{-1};
  std::uint32_t data_crc_{0U};
  std::uint64_t bytes_written_{0U};
};

}  // namespace uav_odom::log
