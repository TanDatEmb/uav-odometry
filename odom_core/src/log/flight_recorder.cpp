// M16 lock-free FlightRecorder over McapWriter: per-producer SPSC, 30s Tier-2, checkpoints & quota.
#include "odom_core/log/flight_recorder.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <optional>

#include "odom_core/types/params_generated.hpp"
namespace uav_odom::log
{
using namespace types;
namespace
{
namespace fs = std::filesystem;
constexpr std::size_t kNumChan = 8U, kNumBufCap = 64U;
constexpr double kGiga = 1.0e9, kMegaSi = 1.0e6;  // M15 sizes are SI: 1 MB = 1e6 B, 1 GB = 1e9 B
constexpr int kDecBase = 10;
constexpr const char * kTopics[kNumChan]{"/odom/t1",      "/odom/t2",    "/odom/inno",
                                         "/odom/event",   "/odom/ckpt",  "/odom/t2_imu",
                                         "/odom/t2_scan", "/odom/t3_raw"};
using FileVec = std::vector<std::pair<fs::file_time_type, fs::path>>;
constexpr std::uint16_t ch_u16(LogChannel c) noexcept { return static_cast<std::uint16_t>(c); }
bool chk_io(std::atomic<std::uint64_t> & cnt, bool ok) noexcept
{
  if (!ok) {
    cnt.fetch_add(1U, std::memory_order_relaxed);
  }
  return ok;
}
std::int64_t sec_to_ns(double s) noexcept { return static_cast<std::int64_t>(s * kGiga); }
std::uint64_t gb_to_bytes(double gb) noexcept { return static_cast<std::uint64_t>(gb * kGiga); }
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
// Total .mcap bytes in dir, or nullopt when the directory cannot be read completely. Uses the
// non-throwing increment(ec): the core is built without exceptions, so a throw would terminate.
std::optional<std::uint64_t> scan_dir(
  const std::string & dir, const char * pfx, const std::string & skip, FileVec * out,
  std::uint32_t * next_idx = nullptr) noexcept
{
  std::error_code ec;
  std::uint64_t total = 0U;
  const std::string head = (pfx != nullptr) ? (std::string(pfx) + "_") : "";
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    std::error_code entry_ec;
    if (!it->is_regular_file(entry_ec) || it->path().extension() != ".mcap") {
      continue;
    }
    total += it->file_size(entry_ec);
    if (out != nullptr && it->path().string() != skip) {
      out->emplace_back(it->last_write_time(entry_ec), it->path());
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
}  // namespace
std::size_t FlightRecorder::drain_once(CoreTimeNs now_ns) noexcept
{
  return active_.load(std::memory_order_acquire) ? drain_step(now_ns) : 0U;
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
      static_cast<std::size_t>(params::kTier2RamMax.value * kMegaSi)) {
    return ErrorCode::kOutOfRange;
  }
  std::error_code ec;
  if (!fs::create_directories(cfg.output_dir + "/incidents", ec) && ec) {
    return ErrorCode::kDiskQuotaExceeded;
  }
  cfg_ = cfg;
  cfg_.fifo_bytes =
    cfg_.fifo_bytes ? cfg_.fifo_bytes : gb_to_bytes(params::kLogFifoThreshold.value);
  cfg_.incident_cap_bytes =
    cfg_.incident_cap_bytes ? cfg_.incident_cap_bytes : gb_to_bytes(params::kLogIncidentCap.value);
  ckpt_queue_ = std::make_unique<types::SpscQueue<T1Checkpoint, kCkptQueueCap>>();
  ckpt_scratch_ = std::make_unique<T1Checkpoint>();
  std::vector<LogRecord>(cfg_.tier2_rec_cap).swap(tier2_rec_ring_);
  std::vector<T1Checkpoint>(cfg_.tier2_ckpt_cap).swap(ckpt_ring_);
  rec_total_ = ckpt_total_ = 0U;
  seg_count_ = inc_count_ = msg_seq_ = next_seg_idx_ = next_inc_idx_ = first_lane_ = 0U;
  inc_cap_warn_ = seg_has_time_ = has_inc_ = inc_pending_ = inc_claimed_ = false;
  // A partial index scan would reuse an existing name and truncate that log, so refuse to start.
  if (
    !scan_dir(cfg_.output_dir, "seg", "", nullptr, &next_seg_idx_) ||
    !scan_dir(cfg_.output_dir + "/incidents", "inc", "", nullptr, &next_inc_idx_)) {
    return ErrorCode::kDiskQuotaExceeded;
  }
  drop_count_ = io_error_count_ = tier2_gap_count_ = 0U;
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
  while (drain_step(CoreTimeNs{last_fsync_ns_}) > 0U ||
         (inc_pending_.load(std::memory_order_acquire) && step_incident(last_fsync_ns_))) {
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
    drop_count_.fetch_add(1U, std::memory_order_relaxed);
    return !on ? ErrorCode::kEmpty : ErrorCode::kOutOfRange;
  }
  LogRecord rec{t_ns, 0U, ch_u16(ch), static_cast<std::uint16_t>(len), {}};
  if (len > 0U) {
    std::memcpy(rec.data.data(), data, len);
  }
  const ErrorCode rc = queues_[lidx].try_push(rec);
  (void)chk_io(drop_count_, rc == ErrorCode::kOk);
  return rc;
}
ErrorCode FlightRecorder::try_push_checkpoint(const T1Checkpoint & cp) noexcept
{
  if (!active_.load(std::memory_order_acquire) || ckpt_queue_ == nullptr) {
    return ErrorCode::kEmpty;
  }
  const ErrorCode rc = (cp.pending_ack_count > kMaxPendingAcks || cp.oosm_bytes > kOosmRingBytes)
                         ? ErrorCode::kOutOfRange
                         : ckpt_queue_->try_push(cp);
  (void)chk_io(drop_count_, rc == ErrorCode::kOk);
  return rc;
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
bool FlightRecorder::open_writer(
  McapWriter & writer, const std::string & path, const IncidentMeta * inc) noexcept
{
  McapChannelDef chans[kNumChan]{};
  for (std::size_t idx = 0U; idx < kNumChan; ++idx) {
    chans[idx] = {static_cast<std::uint16_t>(idx + 1U), kTopics[idx]};
  }
  return chk_io(
    io_error_count_, writer.open(path, cfg_.boot_header, chans, kNumChan, inc) == ErrorCode::kOk);
}
bool FlightRecorder::open_new_segment(std::int64_t t_ns) noexcept
{
  if (!open_writer(writer_, seg_path(cfg_.output_dir, "seg", next_seg_idx_), nullptr)) {
    return false;
  }
  seg_start_ns_ = last_fsync_ns_ = t_ns;  // McapWriter::open() already synced the header
  seg_has_time_ = false;
  ++seg_count_;
  ++next_seg_idx_;
  return true;
}
bool FlightRecorder::emit_seg(
  std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) noexcept
{
  if (
    (!writer_.is_open() || writer_.bytes_written() >= cfg_.seg_max_bytes ||
     (seg_has_time_ && (t_ns - seg_start_ns_) >= cfg_.seg_max_ns)) &&
    !open_new_segment(t_ns)) {
    return false;
  }
  if (!seg_has_time_) {
    seg_start_ns_ = t_ns;
    seg_has_time_ = true;
  }
  return chk_io(io_error_count_, writer_.write_message(ch, msg_seq_++, t_ns, ptr, len));
}
// Ring slots not yet exported by an open incident must not be overwritten (M16 retention).
std::size_t FlightRecorder::ring_room(
  std::uint64_t total, std::uint64_t cursor, std::size_t cap) const noexcept
{
  return inc_writer_.is_open() ? (cap - static_cast<std::size_t>(total - cursor)) : cap;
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
    if (t3) {
      continue;
    }
    if (ring_room(rec_total_, inc_rec_cur_, cfg_.tier2_rec_cap) == 0U) {
      tier2_gap_count_.fetch_add(1U, std::memory_order_relaxed);  // Tier-1 copy is on disk
      continue;
    }
    tier2_rec_ring_[rec_total_++ % cfg_.tier2_rec_cap] = rec;
  }
  return count;
}
std::size_t FlightRecorder::drain_step(CoreTimeNs now_ns) noexcept
{
  if (inc_writer_.is_open()) {
    (void)step_incident(now_ns.ns());
  }
  std::size_t count = 0U;
  for (std::size_t idx = 0U; idx < kProducerCount; ++idx) {
    count += drain_lane((first_lane_ + idx) % kProducerCount, cfg_.max_drain_batch);
  }
  ++first_lane_;
  for (std::size_t cnt = 0U;
       cnt < kCkptQueueCap && ckpt_queue_->try_pop(*ckpt_scratch_) == ErrorCode::kOk;
       ++cnt, ++count) {
    const auto & cp = *ckpt_scratch_;
    (void)emit_seg(ch_u16(LogChannel::kCheckpoint), cp.t_ns.ns(), &cp, cp_payload_bytes(cp));
    if (ring_room(ckpt_total_, inc_ckpt_cur_, cfg_.tier2_ckpt_cap) == 0U) {
      tier2_gap_count_.fetch_add(1U, std::memory_order_relaxed);
      continue;
    }
    ckpt_ring_[ckpt_total_++ % cfg_.tier2_ckpt_cap] = cp;
  }
  if (writer_.is_open() && (now_ns.ns() - last_fsync_ns_) >= cfg_.fsync_ns) {
    (void)flush_and_fsync();
    last_fsync_ns_ = now_ns.ns();
  }
  if (!inc_writer_.is_open() && inc_pending_.load(std::memory_order_acquire)) {
    const std::int64_t edge =
      inc_trigger_ns_.load(std::memory_order_relaxed) + sec_to_ns(params::kTier2WindowAfter.value);
    if (
      now_ns.ns() >= edge && (queues_[0].empty() || last_rec_ns_[0] > edge) &&
      (queues_[1].empty() || last_rec_ns_[1] > edge)) {
      (void)step_incident(now_ns.ns());
    }
  }
  return count;
}
bool FlightRecorder::flush_and_fsync() noexcept
{
  return chk_io(io_error_count_, writer_.is_open() && writer_.fsync());
}
void FlightRecorder::begin_incident(std::int64_t now_ns) noexcept
{
  const std::int64_t trig = inc_trigger_ns_.load(std::memory_order_relaxed);
  const std::int64_t w0 = trig - sec_to_ns(params::kTier2WindowBefore.value);
  std::int64_t best = INT64_MIN;
  for (std::size_t idx = 0U; idx < std::min<std::size_t>(ckpt_total_, ckpt_ring_.size()); ++idx) {
    const auto t_ck = ckpt_ring_[idx].t_ns.ns();
    best = (t_ck <= w0 && t_ck > best) ? t_ck : best;
  }
  inc_t0_ = (best == INT64_MIN) ? w0 : best;  // replay base: last checkpoint before the window
  inc_t1_ = trig + sec_to_ns(params::kTier2WindowAfter.value);
  inc_rec_end_ = rec_total_;
  inc_ckpt_end_ = ckpt_total_;
  inc_rec_cur_ = rec_total_ - std::min<std::uint64_t>(rec_total_, cfg_.tier2_rec_cap);
  inc_ckpt_cur_ = ckpt_total_ - std::min<std::uint64_t>(ckpt_total_, cfg_.tier2_ckpt_cap);
  inc_seq_ = 0U;
  inc_ok_ = true;
  inc_fsync_ns_ = now_ns;  // own deadline: segment rotation must not postpone incident fsync
}
bool FlightRecorder::step_incident(std::int64_t now_ns) noexcept
{
  if (!inc_writer_.is_open()) {
    const IncidentMeta meta{
      inc_reason_.load(std::memory_order_relaxed), inc_trigger_ns_.load(std::memory_order_relaxed)};
    if (!open_writer(
          inc_writer_, seg_path(cfg_.output_dir, "incidents/inc", next_inc_idx_), &meta)) {
      return false;
    }
    begin_incident(now_ns);
  }
  std::size_t done = 0U;
  auto emit = [&](std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) {
    if (t_ns >= inc_t0_ && t_ns <= inc_t1_) {
      inc_ok_ = inc_writer_.write_message(ch, inc_seq_++, t_ns, ptr, len) && inc_ok_;
      ++done;
    }
  };
  for (; inc_rec_cur_ < inc_rec_end_ && done < cfg_.max_drain_batch; ++inc_rec_cur_) {
    const auto & rec = tier2_rec_ring_[inc_rec_cur_ % cfg_.tier2_rec_cap];
    emit(rec.channel, rec.t_ns.ns(), rec.data.data(), rec.len);
  }
  for (; inc_ckpt_cur_ < inc_ckpt_end_ && done < cfg_.max_drain_batch; ++inc_ckpt_cur_) {
    const auto & cp = ckpt_ring_[inc_ckpt_cur_ % cfg_.tier2_ckpt_cap];
    emit(ch_u16(LogChannel::kCheckpoint), cp.t_ns.ns(), &cp, cp_payload_bytes(cp));
  }
  if ((now_ns - inc_fsync_ns_) >= cfg_.fsync_ns) {
    inc_ok_ = inc_writer_.fsync() && inc_ok_;
    inc_fsync_ns_ = now_ns;
  }
  if (inc_rec_cur_ < inc_rec_end_ || inc_ckpt_cur_ < inc_ckpt_end_) {
    return true;
  }
  if (!chk_io(io_error_count_, inc_writer_.close() && inc_ok_)) {
    return false;
  }
  last_inc_ns_.store(inc_trigger_ns_.load(std::memory_order_relaxed), std::memory_order_release);
  has_inc_.store(true, std::memory_order_release);
  inc_pending_ = inc_claimed_ = false;
  ++inc_count_;
  ++next_inc_idx_;
  return true;
}
std::uint32_t FlightRecorder::enforce_quota() noexcept
{
  const std::string & dir = cfg_.output_dir;
  const std::string inc_dir = dir + "/incidents";
  const std::string open_seg =
    (writer_.is_open() && next_seg_idx_ > 0U) ? seg_path(dir, "seg", next_seg_idx_ - 1U) : "";
  const std::string open_inc = inc_writer_.is_open() ? seg_path(inc_dir, "inc", next_inc_idx_) : "";
  FileVec seg_files, inc_files;
  const auto inc_scan = scan_dir(inc_dir, nullptr, open_inc, &inc_files);
  const auto seg_scan = scan_dir(dir, nullptr, open_seg, &seg_files);
  if (!inc_scan.has_value() || !seg_scan.has_value()) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    return 0U;  // never prune from a partial listing
  }
  std::uint64_t inc_bytes = inc_scan.value(), all_bytes = seg_scan.value() + inc_scan.value();
  inc_cap_warn_ = (cfg_.incident_cap_bytes > 0U && inc_bytes >= cfg_.incident_cap_bytes);
  return prune_oldest(seg_files, all_bytes, cfg_.fifo_bytes) +
         prune_oldest(inc_files, inc_bytes, cfg_.incident_cap_bytes);
}
}  // namespace uav_odom::log
