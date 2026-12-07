// M16 lock-free FlightRecorder over McapWriter: per-producer SPSC, 30s Tier-2, checkpoints & quota.
#include "odom_core/log/flight_recorder.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>

#include "odom_core/types/params_generated.hpp"
namespace uav_odom::log
{
using namespace types;
namespace
{
constexpr std::size_t kNumChan = 8U, kNumBufCap = 64U;
constexpr double kGiga = 1.0e9, kMibD = 1048576.0;
constexpr int kDecBase = 10;
constexpr const char * kTopics[kNumChan]{"/odom/t1",      "/odom/t2",    "/odom/inno",
                                         "/odom/event",   "/odom/ckpt",  "/odom/t2_imu",
                                         "/odom/t2_scan", "/odom/t3_raw"};
using FileVec = std::vector<std::pair<std::filesystem::file_time_type, std::filesystem::path>>;
constexpr std::uint16_t ch_u16(LogChannel c) noexcept { return static_cast<std::uint16_t>(c); }
bool chk_io(std::atomic<std::uint64_t> & cnt, bool ok) noexcept
{
  if (!ok) {
    cnt.fetch_add(1U, std::memory_order_relaxed);
  }
  return ok;
}
ErrorCode chk_drop(std::atomic<std::uint64_t> & cnt, ErrorCode rc) noexcept
{
  (void)chk_io(cnt, rc == ErrorCode::kOk);
  return rc;
}
std::uint64_t rbase(std::uint64_t t, std::size_t cap) noexcept
{
  return (t > cap) ? (t - cap) : 0U;
}
std::int64_t sec_to_ns(double s) noexcept { return static_cast<std::int64_t>(s * kGiga); }
std::string seg_path(const std::string & dir, const char * pfx, std::uint32_t idx) noexcept
{
  char buf[kNumBufCap]{};
  std::snprintf(buf, sizeof(buf), "%s_%04u.mcap", pfx, idx);
  return dir + "/" + buf;
}
std::size_t cp_payload_bytes(const T1Checkpoint & cp) noexcept
{
  return static_cast<std::size_t>(
           cp.oosm_blob.data() - reinterpret_cast<const std::uint8_t *>(&cp)) +
         std::min<std::size_t>(cp.oosm_bytes, kOosmRingBytes);
}
bool open_mcap(
  McapWriter & w, const std::string & p, const BootHeader & bh, const IncidentMeta * inc) noexcept
{
  std::array<McapChannelDef, kNumChan> chans{};
  for (std::size_t idx = 0U; idx < kNumChan; ++idx) {
    chans[idx] = {static_cast<std::uint16_t>(idx + 1U), kTopics[idx], "raw"};
  }
  return w.open(p, bh, chans.data(), kNumChan, inc) == ErrorCode::kOk;
}
std::uint64_t scan_dir(
  const std::string & dir, const char * pfx, const std::string & skip, FileVec * out,
  std::uint32_t * next_idx = nullptr) noexcept
{
  std::error_code ec;
  std::uint64_t total = 0U;
  const std::string head = (pfx != nullptr) ? (std::string(pfx) + "_") : "";
  for (const auto & ent : std::filesystem::directory_iterator(dir, ec)) {
    if (!ent.is_regular_file(ec) || ent.path().extension() != ".mcap") {
      continue;
    }
    total += ent.file_size(ec);
    if (out != nullptr && ent.path().string() != skip) {
      out->emplace_back(ent.last_write_time(ec), ent.path());
    }
    const std::string stem = ent.path().stem().string();
    if (next_idx == nullptr || stem.rfind(head, 0U) != 0U || stem.size() <= head.size()) {
      continue;
    }
    char * end = nullptr;
    const auto val = std::strtoul(stem.c_str() + head.size(), &end, kDecBase);
    *next_idx =
      (*end == '\0') ? std::max(*next_idx, static_cast<std::uint32_t>(val) + 1U) : *next_idx;
  }
  return total;
}
std::uint32_t prune_dir(
  const std::string & dir, std::uint64_t & total, std::uint64_t cap,
  const std::string & skip) noexcept
{
  std::error_code ec;
  FileVec files;
  (void)scan_dir(dir, nullptr, skip, &files);
  std::sort(files.begin(), files.end());
  std::uint32_t del = 0U;
  for (std::size_t idx = 0U; idx < files.size() && total >= cap; ++idx) {
    const auto fsz = std::filesystem::file_size(files[idx].second, ec);
    if (std::filesystem::remove(files[idx].second, ec)) {
      total = (total > fsz) ? (total - fsz) : 0U;
      ++del;
    }
  }
  return del;
}
}  // namespace
std::size_t FlightRecorder::drain_once(CoreTimeNs now_ns) noexcept
{
  return active_.load(std::memory_order_acquire) ? drain_step(now_ns, cfg_.max_drain_batch) : 0U;
}
ErrorCode FlightRecorder::start(const RecorderConfig & cfg) noexcept
{
  if ((active_.load(std::memory_order_acquire) && !stop()) || !cfg.boot_header.is_valid()) {
    return !cfg.boot_header.is_valid() ? ErrorCode::kBootHeaderInvalid
                                       : ErrorCode::kDiskQuotaExceeded;
  }
  if (
    cfg.output_dir.empty() || cfg.seg_max_bytes == 0U || cfg.seg_max_ns <= 0 || cfg.fsync_ns <= 0 ||
    cfg.fsync_ns > sec_to_ns(params::kTFsyncMax.value) || cfg.tier2_rec_cap == 0U ||
    cfg.tier2_ckpt_cap == 0U || cfg.max_drain_batch == 0U ||
    ((cfg.tier2_rec_cap * sizeof(LogRecord)) + (cfg.tier2_ckpt_cap * sizeof(T1Checkpoint))) >
      static_cast<std::size_t>(params::kTier2RamMax.value * kMibD)) {
    return ErrorCode::kOutOfRange;
  }
  std::error_code ec;
  if (!std::filesystem::create_directories(cfg.output_dir + "/incidents", ec) && ec) {
    return ErrorCode::kDiskQuotaExceeded;
  }
  cfg_ = cfg;
  cfg_.fifo_bytes = cfg_.fifo_bytes
                      ? cfg_.fifo_bytes
                      : static_cast<std::uint64_t>(params::kLogFifoThreshold.value * kGiga);
  cfg_.incident_cap_bytes = cfg_.incident_cap_bytes
                              ? cfg_.incident_cap_bytes
                              : static_cast<std::uint64_t>(params::kLogIncidentCap.value * kGiga);
  ckpt_queue_ = std::make_unique<types::SpscQueue<T1Checkpoint, kCkptQueueCap>>();
  ckpt_scratch_ = std::make_unique<T1Checkpoint>();
  std::vector<LogRecord>(cfg_.tier2_rec_cap).swap(tier2_rec_ring_);
  std::vector<T1Checkpoint>(cfg_.tier2_ckpt_cap).swap(ckpt_ring_);
  rec_total_ = ckpt_total_ = 0U;
  seg_count_ = inc_count_ = msg_seq_ = next_seg_idx_ = next_inc_idx_ = 0U;
  inc_cap_warn_ = seg_has_time_ = false;
  (void)scan_dir(cfg_.output_dir, "seg", "", nullptr, &next_seg_idx_);
  (void)scan_dir(cfg_.output_dir + "/incidents", "inc", "", nullptr, &next_inc_idx_);
  drop_count_ = io_error_count_ = 0U;
  has_inc_ = inc_pending_ = inc_claimed_ = false;
  last_rec_ns_.fill(INT64_MIN);
  if (!open_new_segment(0)) {
    return ErrorCode::kDiskQuotaExceeded;
  }
  active_.store(true, std::memory_order_release);
  return ErrorCode::kOk;
}
bool FlightRecorder::stop() noexcept
{
  if (!active_.exchange(false, std::memory_order_acq_rel)) {
    return true;
  }
  while (drain_step(CoreTimeNs{last_fsync_ns_}, cfg_.max_drain_batch) > 0U || iw_.is_open()) {
  }
  while (inc_pending_.load(std::memory_order_acquire) && step_incident(cfg_.max_drain_batch)) {
  }
  return chk_io(io_error_count_, writer_.close()) &&
         !inc_pending_.load(std::memory_order_acquire) &&
         (io_error_count_.load(std::memory_order_relaxed) == 0U);
}
// RT_HOT_BEGIN
ErrorCode FlightRecorder::try_push_record(
  ProducerLane lane, LogChannel ch, CoreTimeNs t_ns, const void * data, std::size_t len) noexcept
{
  const bool on = active_.load(std::memory_order_acquire);
  const auto lidx = static_cast<std::size_t>(lane);
  if (!on || lidx >= kProducerCount || (len > 0U && data == nullptr) || len > kMaxRecordPayload) {
    return chk_drop(drop_count_, !on ? ErrorCode::kEmpty : ErrorCode::kOutOfRange);
  }
  LogRecord rec{t_ns, 0U, ch_u16(ch), static_cast<std::uint16_t>(len), {}};
  if (len > 0U) {
    std::memcpy(rec.data.data(), data, len);
  }
  return chk_drop(drop_count_, queues_[lidx].try_push(rec));
}
ErrorCode FlightRecorder::try_push_checkpoint(const T1Checkpoint & cp) noexcept
{
  if (!active_.load(std::memory_order_acquire) || ckpt_queue_ == nullptr) {
    return ErrorCode::kEmpty;
  }
  if (cp.pending_ack_count > kMaxPendingAcks || cp.oosm_bytes > kOosmRingBytes) {
    return chk_drop(drop_count_, ErrorCode::kOutOfRange);
  }
  return chk_drop(drop_count_, ckpt_queue_->try_push(cp));
}
void FlightRecorder::request_incident(std::uint16_t reason_code, CoreTimeNs t_trigger_ns) noexcept
{
  if (!active_.load(std::memory_order_acquire)) {
    return;
  }
  const auto cd = sec_to_ns(params::kTier2WindowBefore.value + params::kTier2WindowAfter.value);
  const bool in_cd = has_inc_.load(std::memory_order_acquire) &&
                     (t_trigger_ns.ns() - last_inc_ns_.load(std::memory_order_acquire)) < cd;
  if (in_cd || inc_claimed_.exchange(true, std::memory_order_acq_rel)) {
    return;
  }
  inc_reason_.store(reason_code, std::memory_order_relaxed);
  inc_trigger_ns_.store(t_trigger_ns.ns(), std::memory_order_relaxed);
  inc_pending_.store(true, std::memory_order_release);
}
// RT_HOT_END
bool FlightRecorder::open_new_segment(std::int64_t t_ns) noexcept
{
  const std::string path = seg_path(cfg_.output_dir, "seg", next_seg_idx_);
  if (!chk_io(io_error_count_, open_mcap(writer_, path, cfg_.boot_header, nullptr))) {
    return false;
  }
  seg_start_ns_ = last_fsync_ns_ = t_ns;
  seg_has_time_ = false;
  ++seg_count_;
  ++next_seg_idx_;
  return true;
}
bool FlightRecorder::emit_seg(
  std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) noexcept
{
  const bool due = seg_has_time_ && (t_ns - seg_start_ns_) >= cfg_.seg_max_ns;
  if (
    (!writer_.is_open() || writer_.bytes_written() >= cfg_.seg_max_bytes || due) &&
    !open_new_segment(t_ns)) {
    return false;
  }
  if (!seg_has_time_) {
    seg_start_ns_ = t_ns;
    seg_has_time_ = true;
  }
  return chk_io(io_error_count_, writer_.write_message(ch, msg_seq_++, t_ns, ptr, len));
}
std::size_t FlightRecorder::drain_lane(std::size_t lane, std::size_t max_batch) noexcept
{
  std::size_t count = 0U;
  LogRecord rec{};
  for (; count < max_batch && queues_[lane].try_pop(rec) == ErrorCode::kOk; ++count) {
    last_rec_ns_[lane] = rec.t_ns.ns();
    const bool t2 =
      rec.channel == ch_u16(LogChannel::kTier2Imu) || rec.channel == ch_u16(LogChannel::kTier2Scan);
    const bool t3 = rec.channel == ch_u16(LogChannel::kTier3Raw);
    if (cfg_.tier3_enabled || (!t2 && !t3)) {
      (void)emit_seg(rec.channel, rec.t_ns.ns(), rec.data.data(), rec.len);
    }
    if (!t3) {
      tier2_rec_ring_[rec_total_++ % cfg_.tier2_rec_cap] = rec;
    }
  }
  return count;
}
std::size_t FlightRecorder::drain_step(CoreTimeNs now_ns, std::size_t max_batch) noexcept
{
  std::size_t count = 0U;
  for (std::size_t lane = 0U; lane < kProducerCount; ++lane) {
    count += drain_lane(lane, max_batch);
  }
  for (std::size_t cnt = 0U; cnt < kCkptQueueCap && ckpt_queue_ != nullptr &&
                             ckpt_queue_->try_pop(*ckpt_scratch_) == ErrorCode::kOk;
       ++cnt, ++count) {
    const auto & cp = *ckpt_scratch_;
    (void)emit_seg(ch_u16(LogChannel::kCheckpoint), cp.t_ns.ns(), &cp, cp_payload_bytes(cp));
    ckpt_ring_[ckpt_total_++ % cfg_.tier2_ckpt_cap] = cp;
  }
  if (writer_.is_open() && (now_ns.ns() - last_fsync_ns_) >= cfg_.fsync_ns) {
    (void)flush_and_fsync();
    last_fsync_ns_ = now_ns.ns();
  }
  if (iw_.is_open()) {
    (void)step_incident(max_batch);
  }
  else if (inc_pending_.load(std::memory_order_acquire)) {
    const std::int64_t edge =
      inc_trigger_ns_.load(std::memory_order_relaxed) + sec_to_ns(params::kTier2WindowAfter.value);
    if (
      now_ns.ns() >= edge && (queues_[0].empty() || last_rec_ns_[0] > edge) &&
      (queues_[1].empty() || last_rec_ns_[1] > edge)) {
      (void)step_incident(max_batch);
    }
  }
  return count;
}
bool FlightRecorder::flush_and_fsync() noexcept
{
  return chk_io(
    io_error_count_, writer_.is_open() && writer_.fsync() && (!iw_.is_open() || iw_.fsync()));
}
bool FlightRecorder::step_incident(std::size_t max_batch) noexcept
{
  if (!iw_.is_open()) {
    const std::int64_t trig = inc_trigger_ns_.load(std::memory_order_relaxed);
    const std::string path = seg_path(cfg_.output_dir, "incidents/inc", next_inc_idx_);
    const IncidentMeta inc{inc_reason_.load(std::memory_order_relaxed), trig};
    if (!chk_io(io_error_count_, open_mcap(iw_, path, cfg_.boot_header, &inc))) {
      return false;
    }
    const std::int64_t w0 = trig - sec_to_ns(params::kTier2WindowBefore.value);
    std::int64_t best = INT64_MIN;
    for (std::size_t idx = 0U; idx < std::min<std::size_t>(ckpt_total_, ckpt_ring_.size()); ++idx) {
      best = (ckpt_ring_[idx].t_ns.ns() <= w0) ? std::max(best, ckpt_ring_[idx].t_ns.ns()) : best;
    }
    inc_t0_ = (best == INT64_MIN) ? w0 : best;
    inc_t1_ = trig + sec_to_ns(params::kTier2WindowAfter.value);
    inc_rec_end_ = rec_total_;
    inc_ckpt_end_ = ckpt_total_;
    inc_rec_cur_ = inc_ckpt_cur_ = inc_seq_ = 0U;
    inc_ok_ = true;
  }
  std::size_t done = 0U;
  auto emit = [&](std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) {
    if (t_ns >= inc_t0_ && t_ns <= inc_t1_) {
      inc_ok_ = iw_.write_message(ch, inc_seq_++, t_ns, ptr, len) && inc_ok_;
      ++done;
    }
  };
  inc_rec_cur_ = std::max(inc_rec_cur_, rbase(rec_total_, cfg_.tier2_rec_cap));
  for (; inc_rec_cur_ < inc_rec_end_ && done < max_batch; ++inc_rec_cur_) {
    const auto & rec = tier2_rec_ring_[inc_rec_cur_ % cfg_.tier2_rec_cap];
    emit(rec.channel, rec.t_ns.ns(), rec.data.data(), rec.len);
  }
  inc_ckpt_cur_ = std::max(inc_ckpt_cur_, rbase(ckpt_total_, cfg_.tier2_ckpt_cap));
  for (; inc_ckpt_cur_ < inc_ckpt_end_ && done < max_batch; ++inc_ckpt_cur_) {
    const auto & cp = ckpt_ring_[inc_ckpt_cur_ % cfg_.tier2_ckpt_cap];
    emit(ch_u16(LogChannel::kCheckpoint), cp.t_ns.ns(), &cp, cp_payload_bytes(cp));
  }
  if (inc_rec_cur_ < inc_rec_end_ || inc_ckpt_cur_ < inc_ckpt_end_) {
    return true;
  }
  if (!chk_io(io_error_count_, iw_.close() && inc_ok_)) {
    return false;
  }
  last_inc_ns_.store(inc_trigger_ns_.load(std::memory_order_relaxed), std::memory_order_release);
  has_inc_.store(true, std::memory_order_release);
  inc_pending_.store(false, std::memory_order_release);
  inc_claimed_.store(false, std::memory_order_release);
  ++inc_count_;
  ++next_inc_idx_;
  return true;
}
std::uint32_t FlightRecorder::enforce_quota() noexcept
{
  const std::string inc_dir = cfg_.output_dir + "/incidents";
  const std::string cur = (writer_.is_open() && next_seg_idx_ > 0U)
                            ? seg_path(cfg_.output_dir, "seg", next_seg_idx_ - 1U)
                            : "";
  std::uint64_t inc_b = scan_dir(inc_dir, nullptr, "", nullptr);
  std::uint64_t total = scan_dir(cfg_.output_dir, nullptr, cur, nullptr) + inc_b;
  std::uint32_t del = (cfg_.fifo_bytes > 0U && total >= cfg_.fifo_bytes)
                        ? prune_dir(cfg_.output_dir, total, cfg_.fifo_bytes, cur)
                        : 0U;
  inc_cap_warn_ = (cfg_.incident_cap_bytes > 0U && inc_b >= cfg_.incident_cap_bytes);
  return inc_cap_warn_ ? (del + prune_dir(inc_dir, inc_b, cfg_.incident_cap_bytes, "")) : del;
}
}  // namespace uav_odom::log
