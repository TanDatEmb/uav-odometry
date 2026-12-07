// M16 lock-free FlightRecorder: per-producer SPSC, 30s Tier-2 ring, replay checkpoints, quota (F16).
#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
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
inline constexpr std::size_t kMaxRecordPayload = 576U, kLogQueueCap = 256U, kCkptQueueCap = 4U,
                             kStateDim = 27U, kCovSize = kStateDim * kStateDim,
                             kMaxPendingAcks = 8U, kTier2Rec30s = 92160U, kTier2CkptCount = 7U,
                             kOosmRingBytes = 740000U, kMaxDrainBatch = 64U, kProducerCount = 2U;
inline constexpr std::uint64_t kDefaultSegBytes = 50ULL * 1024ULL * 1024ULL;
inline constexpr std::int64_t kDefaultSegNs = 60'000'000'000LL, kDefaultFsyncNs = 1'000'000'000LL;
enum class ProducerLane : std::uint8_t
{
  kT1 = 0U,
  kT2 = 1U
};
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
struct PendingScanPrior
{
  std::uint64_t scan_id{0U};
  types::CoreTimeNs t_end_ns{};
  types::Transform<types::FrameO, types::FrameI> t_prior{};
  std::array<double, types::kInfoMatSize> p6_cov{};
};
struct T1Checkpoint
{
  types::CoreTimeNs t_ns{};
  std::array<double, kStateDim> x_hat{};
  std::array<double, kCovSize> p_cov{};
  types::Transform<types::FrameO, types::FrameF> frame_f{};
  types::LidarModeState l6_mode{types::LidarModeState::kBootstrap};
  types::LidarQuality s_k{types::LidarQuality::kBlind};
  std::uint32_t oosm_count{0U}, pending_ack_count{0U}, oosm_bytes{0U}, oosm_crc32{0U};
  std::array<PendingScanPrior, kMaxPendingAcks> pending_priors{};
  std::array<std::uint8_t, kOosmRingBytes> oosm_blob{};  // Must stay last for trimmed writes.
};
struct LogRecord
{
  types::CoreTimeNs t_ns{};
  std::uint32_t seq{0U};
  std::uint16_t channel{0U}, len{0U};
  std::array<std::uint8_t, kMaxRecordPayload> data{};
};
static_assert(kMaxRecordPayload >= sizeof(types::LidarInfoPacket), "Must fit LidarInfoPacket");
struct RecorderConfig
{
  std::string output_dir{};
  BootHeader boot_header{};
  std::uint64_t seg_max_bytes{kDefaultSegBytes}, quota_bytes{0U}, fifo_bytes{0U},
    incident_cap_bytes{0U};
  std::int64_t seg_max_ns{kDefaultSegNs}, fsync_ns{kDefaultFsyncNs};
  std::size_t tier2_rec_cap{kTier2Rec30s}, tier2_ckpt_cap{kTier2CkptCount},
    max_drain_batch{kMaxDrainBatch};
  bool tier3_enabled{false};
};
class FlightRecorder
{
public:
  FlightRecorder() noexcept = default;
  ~FlightRecorder() noexcept { (void)stop(); }
  FlightRecorder(const FlightRecorder &) = delete;
  FlightRecorder & operator=(const FlightRecorder &) = delete;
  [[nodiscard]] types::ErrorCode start(const RecorderConfig & cfg) noexcept;
  [[nodiscard]] bool stop() noexcept;
  [[nodiscard]] types::ErrorCode try_push_record(
    ProducerLane lane, LogChannel ch, types::CoreTimeNs t_ns, const void * data,
    std::size_t len) noexcept;
  [[nodiscard]] types::ErrorCode try_push_checkpoint(const T1Checkpoint & cp) noexcept;
  void request_incident(std::uint16_t reason_code, types::CoreTimeNs t_trigger_ns) noexcept;
  std::size_t drain_once(types::CoreTimeNs now_ns) noexcept;
  [[nodiscard]] bool flush_and_fsync() noexcept;
  std::uint32_t enforce_quota() noexcept;
  [[nodiscard]] std::uint64_t drop_count() const noexcept { return drop_count_.load(); }
  [[nodiscard]] std::uint64_t io_error_count() const noexcept { return io_error_count_.load(); }
  // Records kept out of the Tier-2 ring while an incident export still needed those slots.
  [[nodiscard]] std::uint64_t tier2_gap_count() const noexcept { return tier2_gap_count_.load(); }
  [[nodiscard]] std::uint32_t segment_count() const noexcept { return seg_count_; }
  [[nodiscard]] std::uint32_t incident_count() const noexcept { return inc_count_; }
  [[nodiscard]] bool incident_cap_warn() const noexcept { return inc_cap_warn_; }
  [[nodiscard]] std::size_t allocated_tier2_ram_bytes() const noexcept
  {
    return (tier2_rec_ring_.capacity() * sizeof(LogRecord)) +
           (ckpt_ring_.capacity() * sizeof(T1Checkpoint));
  }
  [[nodiscard]] static constexpr std::size_t full_tier2_ram_bytes() noexcept
  {
    return (kTier2Rec30s * sizeof(LogRecord)) + (kTier2CkptCount * sizeof(T1Checkpoint));
  }

private:
  bool open_writer(
    McapWriter & writer, const std::string & path, const IncidentMeta * inc) noexcept;
  bool open_new_segment(std::int64_t t_ns) noexcept;
  bool emit_seg(std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) noexcept;
  std::size_t drain_lane(std::size_t lane, std::size_t max_batch) noexcept;
  std::size_t drain_step(types::CoreTimeNs now_ns) noexcept;
  [[nodiscard]] std::size_t ring_room(
    std::uint64_t total, std::uint64_t cursor, std::size_t cap) const noexcept;
  void begin_incident(std::int64_t now_ns) noexcept;
  bool step_incident(std::int64_t now_ns) noexcept;

  std::atomic<bool> active_{false}, has_inc_{false}, inc_pending_{false}, inc_claimed_{false};
  std::atomic<std::int64_t> last_inc_ns_{0}, inc_trigger_ns_{0};
  std::atomic<std::uint16_t> inc_reason_{0U};
  std::atomic<std::uint64_t> drop_count_{0U}, io_error_count_{0U}, tier2_gap_count_{0U};
  RecorderConfig cfg_{};
  McapWriter writer_{}, inc_writer_{};
  bool seg_has_time_{false}, inc_cap_warn_{false}, inc_ok_{true};
  std::uint32_t seg_count_{0U}, inc_count_{0U}, next_seg_idx_{0U}, next_inc_idx_{0U}, msg_seq_{0U},
    inc_seq_{0U}, first_lane_{0U}, inc_fail_count_{0U};
  std::int64_t seg_start_ns_{0}, last_fsync_ns_{0}, inc_fsync_ns_{0}, inc_t0_{0}, inc_t1_{0};
  std::array<std::int64_t, kProducerCount> last_rec_ns_{};
  std::array<types::SpscQueue<LogRecord, kLogQueueCap>, kProducerCount> queues_{};
  std::unique_ptr<types::SpscQueue<T1Checkpoint, kCkptQueueCap>> ckpt_queue_{};
  std::unique_ptr<T1Checkpoint> ckpt_scratch_{};
  std::vector<LogRecord> tier2_rec_ring_{};
  std::vector<T1Checkpoint> ckpt_ring_{};
  std::uint64_t rec_total_{0U}, ckpt_total_{0U}, inc_rec_cur_{0U}, inc_rec_end_{0U},
    inc_ckpt_cur_{0U}, inc_ckpt_end_{0U};
};
}  // namespace uav_odom::log
