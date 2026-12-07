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
using types::CoreTimeNs;
using types::ErrorCode;
namespace
{
constexpr std::size_t kNumChan = 8U, kNumBufCap = 64U;
constexpr std::int64_t kNsPerSec = 1'000'000'000LL;
constexpr std::uint64_t kBytesPerGb = 1'000'000'000ULL, kBytesPerMib = 1024ULL * 1024ULL;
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
// Oldest checkpoint at/before t0 is the replay base; window must start there.
std::int64_t window_start(const std::vector<T1Checkpoint> & ring, std::size_t cnt, std::int64_t t0)
{
  std::int64_t best = INT64_MIN;
  for (std::size_t idx = 0U; idx < cnt; ++idx) {
    best = (ring[idx].t_ns.ns() <= t0) ? std::max(best, ring[idx].t_ns.ns()) : best;
  }
  return (best == INT64_MIN) ? t0 : best;
}
std::uint64_t def_gb(std::uint64_t cur, double gb) noexcept
{
  return (cur != 0U) ? cur : static_cast<std::uint64_t>(gb * static_cast<double>(kBytesPerGb));
}
std::int64_t sec_to_ns(double s) noexcept
{
  return static_cast<std::int64_t>(s * static_cast<double>(kNsPerSec));
}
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
template <typename T>
void ring_push(std::vector<T> & r, std::size_t & head, std::size_t & count, const T & v) noexcept
{
  r[head] = v;
  head = (head + 1U) % r.size();
  count = std::min(count + 1U, r.size());
}
bool open_mcap(
  McapWriter & w, const std::string & p, const BootHeader & bh, const IncidentMeta * inc) noexcept
{
  std::array<McapChannelDef, kNumChan> chans{};
  for (std::size_t idx = 0U; idx < kNumChan; ++idx) {
    chans[idx] = {static_cast<std::uint16_t>(idx + 1U), kTopics[idx], "raw"};
  }
  return w.open(p, bh, chans.data(), kNumChan, inc) == types::ErrorCode::kOk;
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
      static_cast<std::size_t>(params::kTier2RamMax.value * static_cast<double>(kBytesPerMib))) {
    return ErrorCode::kOutOfRange;
  }
  std::error_code ec;
  if (!std::filesystem::create_directories(cfg.output_dir + "/incidents", ec) && ec) {
    return ErrorCode::kDiskQuotaExceeded;
  }
  cfg_ = cfg;
  cfg_.quota_bytes = def_gb(cfg_.quota_bytes, params::kLogQuota.value);
  cfg_.fifo_bytes = def_gb(cfg_.fifo_bytes, params::kLogFifoThreshold.value);
  cfg_.incident_cap_bytes = def_gb(cfg_.incident_cap_bytes, params::kLogIncidentCap.value);
  ckpt_queue_ = std::make_unique<types::SpscQueue<T1Checkpoint, kCkptQueueCap>>();
  ckpt_scratch_ = std::make_unique<T1Checkpoint>();
  tier2_rec_ring_.assign(cfg_.tier2_rec_cap, LogRecord{});
  ckpt_ring_.assign(cfg_.tier2_ckpt_cap, T1Checkpoint{});
  rec_head_ = rec_count_ = ckpt_head_ = ckpt_count_ = seg_count_ = inc_count_ = msg_seq_ =
    next_seg_idx_ = next_inc_idx_ = 0U;
  inc_cap_warn_ = seg_has_time_ = false;
  (void)scan_dir(cfg_.output_dir, "seg", "", nullptr, &next_seg_idx_);
  (void)scan_dir(cfg_.output_dir + "/incidents", "inc", "", nullptr, &next_inc_idx_);
  drop_count_ = io_error_count_ = 0U;
  has_inc_ = inc_pending_ = inc_claimed_ = false;
  last_rec_ns_.fill(INT64_MIN);
  if (!open_new_segment(CoreTimeNs{0})) {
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
  while (drain_step(last_fsync_ns_, cfg_.max_drain_batch) > 0U) {
  }
  bool ok = !inc_pending_.load(std::memory_order_acquire) ||
            dump_incident(CoreTimeNs{inc_trigger_ns_.load(std::memory_order_relaxed)});
  ok = chk_io(io_error_count_, writer_.close()) && ok;
  return ok && (io_error_count_.load(std::memory_order_relaxed) == 0U);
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
bool FlightRecorder::open_new_segment(CoreTimeNs t_ns) noexcept
{
  const std::string path = seg_path(cfg_.output_dir, "seg", next_seg_idx_);
  if (!chk_io(io_error_count_, open_mcap(writer_, path, cfg_.boot_header, nullptr))) {
    return false;
  }
  cur_seg_path_ = path;
  seg_start_ns_ = last_fsync_ns_ = t_ns;
  seg_has_time_ = false;
  ++seg_count_;
  ++next_seg_idx_;
  return true;
}
bool FlightRecorder::emit_seg(
  std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) noexcept
{
  const bool due = seg_has_time_ && (t_ns - seg_start_ns_.ns()) >= cfg_.seg_max_ns;
  if (
    (!writer_.is_open() || writer_.bytes_written() >= cfg_.seg_max_bytes || due) &&
    !open_new_segment(CoreTimeNs{t_ns})) {
    return false;
  }
  if (!seg_has_time_) {
    seg_start_ns_ = CoreTimeNs{t_ns};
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
      ring_push(tier2_rec_ring_, rec_head_, rec_count_, rec);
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
    (void)emit_seg(
      ch_u16(LogChannel::kCheckpoint), ckpt_scratch_->t_ns.ns(), ckpt_scratch_.get(),
      cp_payload_bytes(*ckpt_scratch_));
    ring_push(ckpt_ring_, ckpt_head_, ckpt_count_, *ckpt_scratch_);
  }
  if (writer_.is_open() && (now_ns.ns() - last_fsync_ns_.ns()) >= cfg_.fsync_ns) {
    (void)flush_and_fsync();
    last_fsync_ns_ = now_ns;
  }
  const std::int64_t post_edge =
    inc_trigger_ns_.load(std::memory_order_relaxed) + sec_to_ns(params::kTier2WindowAfter.value);
  if (
    inc_pending_.load(std::memory_order_acquire) && now_ns.ns() >= post_edge &&
    (queues_[0].empty() || last_rec_ns_[0] >= post_edge) &&
    (queues_[1].empty() || last_rec_ns_[1] >= post_edge)) {
    (void)dump_incident(CoreTimeNs{inc_trigger_ns_.load(std::memory_order_relaxed)});
  }
  return count;
}
bool FlightRecorder::flush_and_fsync() noexcept
{
  return chk_io(io_error_count_, writer_.is_open() && writer_.fsync());
}
bool FlightRecorder::dump_incident(CoreTimeNs trig_ns) noexcept
{
  const std::string path = seg_path(cfg_.output_dir + "/incidents", "inc", next_inc_idx_);
  const IncidentMeta inc{inc_reason_.load(std::memory_order_relaxed), trig_ns.ns()};
  McapWriter iw;
  if (!chk_io(io_error_count_, open_mcap(iw, path, cfg_.boot_header, &inc))) {
    return false;
  }
  const auto t0 = window_start(
    ckpt_ring_, ckpt_count_, trig_ns.ns() - sec_to_ns(params::kTier2WindowBefore.value));
  const auto t1 = trig_ns.ns() + sec_to_ns(params::kTier2WindowAfter.value);
  std::uint32_t seq = 0U;
  bool ok = true;
  const std::size_t rs = (rec_count_ == cfg_.tier2_rec_cap) ? rec_head_ : 0U;
  for (std::size_t idx = 0U; idx < rec_count_; ++idx) {
    const LogRecord & r = tier2_rec_ring_[(rs + idx) % cfg_.tier2_rec_cap];
    if (r.t_ns.ns() >= t0 && r.t_ns.ns() <= t1) {
      ok = iw.write_message(r.channel, seq++, r.t_ns.ns(), r.data.data(), r.len) && ok;
    }
  }
  const auto cp_ch = ch_u16(LogChannel::kCheckpoint);
  const std::size_t cs = (ckpt_count_ == cfg_.tier2_ckpt_cap) ? ckpt_head_ : 0U;
  for (std::size_t idx = 0U; idx < ckpt_count_; ++idx) {
    const T1Checkpoint & cp = ckpt_ring_[(cs + idx) % cfg_.tier2_ckpt_cap];
    if (cp.t_ns.ns() >= t0 && cp.t_ns.ns() <= t1) {
      ok = iw.write_message(cp_ch, seq++, cp.t_ns.ns(), &cp, cp_payload_bytes(cp)) && ok;
    }
  }
  if (!chk_io(io_error_count_, iw.close() && ok)) {
    return false;
  }
  last_inc_ns_.store(trig_ns.ns(), std::memory_order_release);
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
  std::uint64_t inc_b = scan_dir(inc_dir, nullptr, "", nullptr);
  std::uint64_t total = scan_dir(cfg_.output_dir, nullptr, cur_seg_path_, nullptr) + inc_b;
  std::uint32_t del = (cfg_.fifo_bytes > 0U && total >= cfg_.fifo_bytes)
                        ? prune_dir(cfg_.output_dir, total, cfg_.fifo_bytes, cur_seg_path_)
                        : 0U;
  inc_cap_warn_ = (cfg_.incident_cap_bytes > 0U && inc_b >= cfg_.incident_cap_bytes);
  return inc_cap_warn_ ? (del + prune_dir(inc_dir, inc_b, cfg_.incident_cap_bytes, "")) : del;
}
}  // namespace uav_odom::log
