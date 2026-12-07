// M16 lock-free FlightRecorder: Tier 1-3 writer, 5 s checkpoints, Tier-2 ring, quota (F16).
#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "odom_core/log/mcap_writer.hpp"
#include "odom_core/types/frames.hpp"
#include "odom_core/types/icd_structs.hpp"
#include "odom_core/types/result.hpp"
#include "odom_core/types/spsc_queue.hpp"
#include "odom_core/types/timestamps.hpp"

namespace uav_odom::log
{

inline constexpr std::size_t kMaxRecordPayload = 256U, kLogQueueCap = 256U, kCkptQueueCap = 16U,
                             kStateDim = 27U, kCovSize = kStateDim * kStateDim,
                             kTier2Points30s = 6000000U, kTier2Imu30s = 6000U, kTier2CkptCount = 7U,
                             kOosmRingBytes = 740000U, kCompressedPtBytes = 8U;
inline constexpr std::uint64_t kDefaultSegBytes = 50ULL * 1024ULL * 1024ULL;
inline constexpr std::int64_t kDefaultSegNs = 60'000'000'000LL, kDefaultFsyncNs = 1'000'000'000LL;

enum class LogChannel : std::uint8_t
{
  kT1 = 1U,
  kT2 = 2U,
  kInnovation = 3U,
  kEvent = 4U,
  kCheckpoint = 5U,
  kTier2Imu = 6U,
  kTier2Scan = 7U,
  kTier3Raw = 8U
};

struct CompressedPoint
{
  std::uint16_t range_mm{0U}, az_cdeg{0U}, el_cdeg{0U};
  std::uint8_t refl{0U}, tag{0U};
};
static_assert(sizeof(CompressedPoint) == kCompressedPtBytes, "CompressedPoint must be 8 bytes");

struct T1Checkpoint
{
  types::CoreTimeNs t_ns{};
  std::array<double, kStateDim> x_hat{};
  std::array<double, kCovSize> p_cov{};
  types::Transform<types::FrameO, types::FrameF> frame_f{};
  types::LidarModeState l6_mode{types::LidarModeState::kBootstrap};
  types::LidarQuality s_k{types::LidarQuality::kBlind};
  std::uint32_t oosm_count{0U}, pending_ack_count{0U}, oosm_crc32{0U};
};

struct LogRecord
{
  types::CoreTimeNs t_ns{};
  std::uint32_t seq{0U};
  std::uint16_t channel{0U}, len{0U};
  std::array<std::uint8_t, kMaxRecordPayload> data{};
};

struct RecorderConfig
{
  std::string output_dir{};
  BootHeader boot_header{};
  std::uint64_t seg_max_bytes{kDefaultSegBytes}, quota_bytes{0U}, fifo_bytes{0U},
    incident_cap_bytes{0U};
  std::int64_t seg_max_ns{kDefaultSegNs}, fsync_ns{kDefaultFsyncNs};
  std::size_t tier2_ring_cap{kLogQueueCap};
};

class FlightRecorder
{
public:
  FlightRecorder() noexcept = default;
  ~FlightRecorder() noexcept;
  FlightRecorder(const FlightRecorder &) = delete;
  FlightRecorder & operator=(const FlightRecorder &) = delete;

  [[nodiscard]] types::ErrorCode start(const RecorderConfig & cfg) noexcept;
  [[nodiscard]] bool stop() noexcept;
  [[nodiscard]] types::ErrorCode try_push_record(
    LogChannel ch, types::CoreTimeNs t_ns, const void * data, std::size_t len) noexcept;
  [[nodiscard]] types::ErrorCode try_push_checkpoint(const T1Checkpoint & cp) noexcept;
  void request_incident(std::uint16_t reason_code, types::CoreTimeNs t_trigger_ns) noexcept;
  std::size_t drain_once(types::CoreTimeNs now_ns) noexcept;
  [[nodiscard]] bool flush_and_fsync() noexcept;
  std::uint32_t enforce_quota() noexcept;

  [[nodiscard]] std::uint64_t drop_count() const noexcept;
  [[nodiscard]] std::uint64_t io_error_count() const noexcept;
  [[nodiscard]] std::uint32_t segment_count() const noexcept { return seg_count_; }
  [[nodiscard]] std::uint32_t incident_count() const noexcept { return inc_count_; }
  [[nodiscard]] bool incident_cap_warn() const noexcept { return inc_cap_warn_; }
  [[nodiscard]] static constexpr std::size_t full_tier2_ram_bytes() noexcept
  {
    return (kTier2Points30s * sizeof(CompressedPoint)) + (kTier2Imu30s * sizeof(types::ImuSample)) +
           (kTier2CkptCount * (sizeof(T1Checkpoint) + kOosmRingBytes));
  }

private:
  bool open_new_segment(types::CoreTimeNs t_ns) noexcept;
  bool write_msg(std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) noexcept;
  bool dump_incident(types::CoreTimeNs trig_ns) noexcept;

  std::atomic<bool> active_{false}, has_inc_{false}, inc_pending_{false};
  std::atomic<std::int64_t> last_inc_ns_{0}, inc_trigger_ns_{0};
  std::atomic<std::uint16_t> inc_reason_{0U};
  std::atomic<std::uint64_t> drop_count_{0U}, io_error_count_{0U};

  RecorderConfig cfg_{};
  McapWriter writer_{};
  bool seg_has_time_{false}, inc_cap_warn_{false};
  std::string cur_seg_path_{};
  std::uint32_t seg_count_{0U}, inc_count_{0U}, msg_seq_{0U};
  types::CoreTimeNs seg_start_ns_{}, last_fsync_ns_{};
  types::SpscQueue<LogRecord, kLogQueueCap> queue_{};
  types::SpscQueue<T1Checkpoint, kCkptQueueCap> ckpt_queue_{};
  std::vector<LogRecord> tier2_ring_{};
  std::array<T1Checkpoint, kTier2CkptCount> ckpt_ring_{};
  std::size_t tier2_head_{0U}, tier2_count_{0U}, ckpt_head_{0U}, ckpt_count_{0U};
};

}  // namespace uav_odom::log
