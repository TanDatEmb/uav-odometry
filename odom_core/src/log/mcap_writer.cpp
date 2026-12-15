// Pure C++17 MCAP v0 writer implementation (M16, F16).
#include "odom_core/log/mcap_writer.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "odom_core/preprocess/body_filter.hpp"

namespace uav_odom::log
{
namespace
{

constexpr std::uint8_t kOpHeader = 0x01U, kOpFooter = 0x02U, kOpChannel = 0x04U, kOpMessage = 0x05U,
                       kOpMetadata = 0x0CU, kOpDataEnd = 0x0FU;
constexpr std::size_t kMagicLen = 8U, kRecHdrLen = 9U, kMsgHdrLen = 22U, kDataEndLen = 4U;
constexpr std::size_t kFooterLen = 20U, kNumBufCap = 64U, kByteBits = 8U, kDwordBytes = 4U;
constexpr std::uint32_t kCrcPoly = 0xEDB88320U, kCrcInit = 0xFFFFFFFFU, kByteMask = 0xFFU;
constexpr mode_t kFileMode = 0644;
constexpr std::uint8_t kMagic[kMagicLen] = {0x89U, 'M', 'C', 'A', 'P', '0', '\r', '\n'};

using KvList = std::vector<std::pair<const char *, std::string>>;

[[nodiscard]] std::uint32_t crc_step(
  std::uint32_t crc, const std::uint8_t * ptr, std::size_t len) noexcept
{
  std::uint32_t c = crc ^ kCrcInit;
  for (std::size_t idx = 0U; idx < len; ++idx) {
    c ^= ptr[idx];
    for (std::uint32_t bit = 0U; bit < kByteBits; ++bit) {
      c = ((c & 1U) != 0U) ? ((c >> 1U) ^ kCrcPoly) : (c >> 1U);
    }
  }
  return c ^ kCrcInit;
}

template <typename U>
void put_le(std::uint8_t * dst, std::size_t & pos, U val) noexcept
{
  for (std::size_t idx = 0U; idx < sizeof(U); ++idx) {
    dst[pos++] = static_cast<std::uint8_t>((val >> (idx * kByteBits)) & kByteMask);
  }
}

template <typename U>
void app_le(std::vector<std::uint8_t> & buf, U val)
{
  const std::size_t off = buf.size();
  buf.resize(off + sizeof(U));
  std::size_t pos = off;
  put_le(buf.data(), pos, val);
}

void app_str(std::vector<std::uint8_t> & buf, const char * s, std::size_t len)
{
  app_le(buf, static_cast<std::uint32_t>(len));
  const auto * raw = reinterpret_cast<const std::uint8_t *>(s);
  buf.insert(buf.end(), raw, raw + len);
}

bool write_all(int fd, const void * buf, std::size_t len) noexcept
{
  const auto * bytes = static_cast<const std::uint8_t *>(buf);
  for (std::size_t done = 0U; done < len;) {
    const ssize_t n = ::write(fd, bytes + done, len - done);
    if (n > 0) {
      done += static_cast<std::size_t>(n);
    }
    else if (n >= 0 || errno != EINTR) {
      return false;
    }
  }
  return true;
}

bool emit_rec(
  int fd, std::uint8_t op, const std::vector<std::uint8_t> & body, std::uint32_t * crc) noexcept
{
  std::uint8_t hdr[kRecHdrLen]{};
  std::size_t pos = 0U;
  hdr[pos++] = op;
  put_le(hdr, pos, static_cast<std::uint64_t>(body.size()));
  if (
    !write_all(fd, hdr, kRecHdrLen) ||
    (!body.empty() && !write_all(fd, body.data(), body.size()))) {
    return false;
  }
  if (crc != nullptr) {
    *crc = crc_step(crc_step(*crc, hdr, kRecHdrLen), body.data(), body.size());
  }
  return true;
}

bool emit_meta(
  int fd, const char * name, const KvList & kvs, std::uint32_t & crc,
  std::uint64_t & bytes) noexcept
{
  std::vector<std::uint8_t> rec;
  app_str(rec, name, std::strlen(name));
  const std::size_t lp = rec.size();
  app_le(rec, static_cast<std::uint32_t>(0U));
  for (const auto & item : kvs) {
    app_str(rec, item.first, std::strlen(item.first));
    app_str(rec, item.second.data(), item.second.size());
  }
  std::size_t pos = lp;
  put_le(rec.data(), pos, static_cast<std::uint32_t>(rec.size() - lp - kDwordBytes));
  if (!emit_rec(fd, kOpMetadata, rec, &crc)) {
    return false;
  }
  bytes += kRecHdrLen + rec.size();
  return true;
}

std::string fmt_dbl(const char * fmt, double val)
{
  char buf[kNumBufCap]{};
  std::snprintf(buf, sizeof(buf), fmt, val);
  return buf;
}

bool write_boot_meta(
  int fd, const BootHeader & h, std::uint32_t & crc, std::uint64_t & bytes) noexcept
{
  const KvList kvs{
    {"git_commit", h.git_commit},
    {"build_flags", h.build_flags},
    {"cpu_arch", h.cpu_arch},
    {"airframe_id", h.airframe_id},
    {"lidar_serial", h.lidar_serial},
    {"extrinsics_sha256", h.extrinsics_sha256},
    {"m15_config_sha256", h.m15_config_sha256},
    {"px4_config_sha256", h.px4_config_sha256},
    {"c_body_x_m", fmt_dbl("%.17g", h.c_body_l_m[0])},
    {"c_body_y_m", fmt_dbl("%.17g", h.c_body_l_m[1])},
    {"c_body_z_m", fmt_dbl("%.17g", h.c_body_l_m[2])},
    {"r_body_m", fmt_dbl("%.17g", h.r_body_m)},
    {"git_dirty", h.git_dirty ? "true" : "false"},
    {"origin_lat_deg", fmt_dbl("%.9f", h.origin_lat_deg)},
    {"origin_alt_m", fmt_dbl("%.6f", h.origin_alt_m)},
    {"origin_gamma_mps2", fmt_dbl("%.9f", h.origin_gamma_mps2)}};
  return emit_meta(fd, "uav_odom.boot_header", kvs, crc, bytes);
}

bool write_incident_meta(
  int fd, const IncidentMeta & inc, std::uint32_t & crc, std::uint64_t & bytes) noexcept
{
  return emit_meta(
    fd, "uav_odom.incident",
    {{"reason_code", std::to_string(inc.reason_code)},
     {"trigger_ns", std::to_string(inc.trigger_ns)}},
    crc, bytes);
}

bool write_channels(
  int fd, const McapChannelDef * channels, std::size_t count, std::uint32_t & crc,
  std::uint64_t & bytes) noexcept
{
  for (std::size_t idx = 0U; idx < count; ++idx) {
    const char * topic = (channels[idx].topic != nullptr) ? channels[idx].topic : "";
    const char * enc = (channels[idx].encoding != nullptr) ? channels[idx].encoding : "raw";
    std::vector<std::uint8_t> ch;
    app_le(ch, channels[idx].id);
    app_le(ch, static_cast<std::uint16_t>(0U));
    app_str(ch, topic, std::strlen(topic));
    app_str(ch, enc, std::strlen(enc));
    app_le(ch, static_cast<std::uint32_t>(0U));
    if (!emit_rec(fd, kOpChannel, ch, &crc)) {
      return false;
    }
    bytes += kRecHdrLen + ch.size();
  }
  return true;
}

}  // namespace
bool BootHeader::is_valid() const noexcept
{
  const bool strings_ok = !git_commit.empty() && !build_flags.empty() && !cpu_arch.empty() &&
                          !airframe_id.empty() && !lidar_serial.empty() &&
                          !extrinsics_sha256.empty() && !m15_config_sha256.empty() &&
                          !px4_config_sha256.empty();
  return strings_ok && preprocess::make_body_ball(c_body_l_m, r_body_m).is_ok() &&
         std::isfinite(origin_lat_deg) && std::isfinite(origin_alt_m) &&
         std::isfinite(origin_gamma_mps2) && (origin_gamma_mps2 > 0.0);
}

McapWriter::~McapWriter() noexcept { (void)close(); }

types::ErrorCode McapWriter::open(
  const std::string & path, const BootHeader & header, const McapChannelDef * channels,
  std::size_t channel_count, const IncidentMeta * incident) noexcept
{
  if (!close()) {
    return types::ErrorCode::kDiskQuotaExceeded;
  }
  bytes_written_ = 0U;
  if (!header.is_valid()) {
    return types::ErrorCode::kBootHeaderInvalid;
  }
  if (path.empty() || (channel_count > 0U && channels == nullptr)) {
    return types::ErrorCode::kOutOfRange;
  }
  const int fd = ::open(path.c_str(), O_CREAT | O_WRONLY | O_TRUNC, kFileMode);
  if (fd < 0) {
    return types::ErrorCode::kDiskQuotaExceeded;
  }
  std::vector<std::uint8_t> hdr;
  app_str(hdr, "", 0U);
  app_str(hdr, "uav_odom", sizeof("uav_odom") - 1U);
  std::uint32_t crc = crc_step(0U, kMagic, kMagicLen);
  std::uint64_t bytes = kMagicLen + kRecHdrLen + hdr.size();
  const bool ok = write_all(fd, kMagic, kMagicLen) && emit_rec(fd, kOpHeader, hdr, &crc) &&
                  write_boot_meta(fd, header, crc, bytes) &&
                  (incident == nullptr || write_incident_meta(fd, *incident, crc, bytes)) &&
                  write_channels(fd, channels, channel_count, crc, bytes) && (::fsync(fd) == 0);
  if (!ok) {
    ::close(fd);
    return types::ErrorCode::kDiskQuotaExceeded;
  }
  fd_ = fd;
  data_crc_ = crc;
  bytes_written_ = bytes;
  return types::ErrorCode::kOk;
}

bool McapWriter::write_message(
  std::uint16_t channel_id, std::uint32_t seq, std::int64_t log_time_ns, const void * data,
  std::size_t len) noexcept
{
  if (fd_ < 0 || (len > 0U && data == nullptr)) {
    return false;
  }
  std::uint8_t hdr[kRecHdrLen + kMsgHdrLen]{};
  std::size_t pos = 0U;
  hdr[pos++] = kOpMessage;
  put_le(hdr, pos, static_cast<std::uint64_t>(kMsgHdrLen + len));
  put_le(hdr, pos, channel_id);
  put_le(hdr, pos, seq);
  put_le(hdr, pos, static_cast<std::uint64_t>(log_time_ns));
  put_le(hdr, pos, static_cast<std::uint64_t>(log_time_ns));
  if (!write_all(fd_, hdr, sizeof(hdr)) || (len > 0U && !write_all(fd_, data, len))) {
    const auto off = static_cast<off_t>(bytes_written_);
    if (::ftruncate(fd_, off) != 0 || ::lseek(fd_, off, SEEK_SET) != off) {
      ::close(fd_);
      fd_ = -1;
    }
    return false;
  }
  data_crc_ =
    crc_step(crc_step(data_crc_, hdr, sizeof(hdr)), static_cast<const std::uint8_t *>(data), len);
  bytes_written_ += kRecHdrLen + kMsgHdrLen + len;
  return true;
}

bool McapWriter::fsync() noexcept { return (fd_ >= 0) && (::fsync(fd_) == 0); }

bool McapWriter::close() noexcept
{
  if (fd_ < 0) {
    return true;
  }
  std::vector<std::uint8_t> end_body(kDataEndLen, 0U), ftr_body(kFooterLen, 0U);
  std::size_t pos = 0U;
  put_le(end_body.data(), pos, data_crc_);
  const bool ok = emit_rec(fd_, kOpDataEnd, end_body, nullptr) &&
                  emit_rec(fd_, kOpFooter, ftr_body, nullptr) &&
                  write_all(fd_, kMagic, kMagicLen) && (::fsync(fd_) == 0);
  const bool closed = (::close(fd_) == 0);
  fd_ = -1;
  if (ok && closed) {
    bytes_written_ += kRecHdrLen + kDataEndLen + kRecHdrLen + kFooterLen + kMagicLen;
  }
  return ok && closed;
}

}  // namespace uav_odom::log
