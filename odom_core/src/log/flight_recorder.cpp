// M16 lock-free FlightRecorder over McapWriter: Tier 1-3, 5 s checkpoints & quota (F16).
#include "odom_core/log/flight_recorder.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <filesystem>

#include "odom_core/types/params_generated.hpp"

namespace uav_odom::log
{
namespace
{

constexpr std::size_t kNumChan = 8U, kNumBufCap = 64U;
constexpr std::int64_t kNsPerSec = 1'000'000'000LL;
constexpr std::uint64_t kBytesPerGb = 1'000'000'000ULL;
constexpr std::array<McapChannelDef, kNumChan> kChannels{{
  {static_cast<std::uint16_t>(LogChannel::kT1), "/odom/t1", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kT2), "/odom/t2", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kInnovation), "/odom/inno", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kEvent), "/odom/event", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kCheckpoint), "/odom/ckpt", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kTier2Imu), "/odom/t2_imu", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kTier2Scan), "/odom/t2_scan", "raw"},
  {static_cast<std::uint16_t>(LogChannel::kTier3Raw), "/odom/t3_raw", "raw"},
}};

using FileEntry = std::pair<std::filesystem::file_time_type, std::filesystem::path>;
using FileVec = std::vector<FileEntry>;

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

std::uint64_t scan_mcap_dir(
  const std::string & dir, const std::string & skip, FileVec * out) noexcept
{
  std::error_code ec;
  std::uint64_t total = 0U;
  for (const auto & ent : std::filesystem::directory_iterator(dir, ec)) {
    if (!ent.is_regular_file(ec) || ent.path().extension() != ".mcap") {
      continue;
    }
    total += ent.file_size(ec);
    if (out != nullptr && ent.path().string() != skip) {
      out->emplace_back(ent.last_write_time(ec), ent.path());
    }
  }
  return total;
}

std::uint32_t prune_dir(
  const std::string & dir, std::uint64_t & total, std::uint64_t cap,
  const std::string & skip) noexcept
{
  std::error_code ec;
  FileVec files;
  (void)scan_mcap_dir(dir, skip, &files);
  std::sort(files.begin(), files.end(), [](const FileEntry & a, const FileEntry & b) {
    return (a.first != b.first) ? (a.first < b.first) : (a.second.filename() < b.second.filename());
  });
  std::uint32_t deleted = 0U;
  for (const auto & item : files) {
    if (total < cap) {
      break;
    }
    const auto fsz = std::filesystem::file_size(item.second, ec);
    if (std::filesystem::remove(item.second, ec)) {
      total = (total > fsz) ? (total - fsz) : 0U;
      ++deleted;
    }
  }
  return deleted;
}

}  // namespace

FlightRecorder::~FlightRecorder() noexcept { (void)stop(); }

types::ErrorCode FlightRecorder::start(const RecorderConfig & cfg) noexcept
{
  if (active_.load(std::memory_order_acquire) && !stop()) {
    return types::ErrorCode::kDiskQuotaExceeded;
  }
  if (!cfg.boot_header.is_valid()) {
    return types::ErrorCode::kBootHeaderInvalid;
  }
  if (
    cfg.output_dir.empty() || cfg.seg_max_bytes == 0U || cfg.seg_max_ns <= 0 || cfg.fsync_ns <= 0 ||
    cfg.fsync_ns > sec_to_ns(params::kTFsyncMax.value) || cfg.tier2_ring_cap == 0U) {
    return types::ErrorCode::kOutOfRange;
  }
  std::error_code ec;
  std::filesystem::create_directories(cfg.output_dir + "/incidents", ec);
  if (ec) {
    return types::ErrorCode::kDiskQuotaExceeded;
  }
  cfg_ = cfg;
  auto def_gb = [](std::uint64_t v, double gb) {
    return (v == 0U) ? static_cast<std::uint64_t>(gb * static_cast<double>(kBytesPerGb)) : v;
  };
  cfg_.quota_bytes = def_gb(cfg_.quota_bytes, params::kLogQuota.value);
  cfg_.fifo_bytes = def_gb(cfg_.fifo_bytes, params::kLogFifoThreshold.value);
  cfg_.incident_cap_bytes = def_gb(cfg_.incident_cap_bytes, params::kLogIncidentCap.value);
  tier2_ring_.assign(cfg_.tier2_ring_cap, LogRecord{});
  tier2_head_ = tier2_count_ = ckpt_head_ = ckpt_count_ = seg_count_ = inc_count_ = msg_seq_ = 0U;
  inc_cap_warn_ = seg_has_time_ = false;
  drop_count_.store(0U, std::memory_order_relaxed);
  io_error_count_.store(0U, std::memory_order_relaxed);
  has_inc_.store(false, std::memory_order_relaxed);
  inc_pending_.store(false, std::memory_order_relaxed);
  if (!open_new_segment(types::CoreTimeNs{0})) {
    return types::ErrorCode::kDiskQuotaExceeded;
  }
  active_.store(true, std::memory_order_release);
  return types::ErrorCode::kOk;
}

bool FlightRecorder::stop() noexcept
{
  if (!active_.load(std::memory_order_acquire)) {
    return true;
  }
  (void)drain_once(last_fsync_ns_);
  bool ok = true;
  if (inc_pending_.load(std::memory_order_acquire)) {
    ok = dump_incident(types::CoreTimeNs{inc_trigger_ns_.load(std::memory_order_relaxed)});
    inc_pending_.store(false, std::memory_order_release);
  }
  if (!writer_.close()) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    ok = false;
  }
  active_.store(false, std::memory_order_release);
  return ok && (io_error_count_.load(std::memory_order_relaxed) == 0U);
}

// RT_HOT_BEGIN
types::ErrorCode FlightRecorder::try_push_record(
  LogChannel ch, types::CoreTimeNs t_ns, const void * data, std::size_t len) noexcept
{
  const bool is_active = active_.load(std::memory_order_acquire);
  if (!is_active || (len > 0U && data == nullptr) || len > kMaxRecordPayload) {
    drop_count_.fetch_add(1U, std::memory_order_relaxed);
    return (!is_active) ? types::ErrorCode::kEmpty : types::ErrorCode::kOutOfRange;
  }
  LogRecord rec{};
  rec.t_ns = t_ns;
  rec.channel = static_cast<std::uint16_t>(ch);
  rec.len = static_cast<std::uint16_t>(len);
  const auto * src = static_cast<const std::uint8_t *>(data);
  for (std::size_t idx = 0U; idx < len; ++idx) {
    rec.data[idx] = src[idx];
  }
  const types::ErrorCode rc = queue_.try_push(rec);
  if (rc != types::ErrorCode::kOk) {
    drop_count_.fetch_add(1U, std::memory_order_relaxed);
  }
  return rc;
}

types::ErrorCode FlightRecorder::try_push_checkpoint(const T1Checkpoint & cp) noexcept
{
  if (!active_.load(std::memory_order_acquire)) {
    return types::ErrorCode::kEmpty;
  }
  const types::ErrorCode rc = ckpt_queue_.try_push(cp);
  if (rc != types::ErrorCode::kOk) {
    drop_count_.fetch_add(1U, std::memory_order_relaxed);
  }
  return rc;
}

void FlightRecorder::request_incident(
  std::uint16_t reason_code, types::CoreTimeNs t_trigger_ns) noexcept
{
  if (!active_.load(std::memory_order_acquire)) {
    return;
  }
  const auto cooldown =
    sec_to_ns(params::kTier2WindowBefore.value + params::kTier2WindowAfter.value);
  const bool in_cd = has_inc_.load(std::memory_order_acquire) &&
                     (t_trigger_ns.ns() - last_inc_ns_.load(std::memory_order_acquire)) < cooldown;
  if (inc_pending_.load(std::memory_order_acquire) || in_cd) {
    return;
  }
  inc_reason_.store(reason_code, std::memory_order_relaxed);
  inc_trigger_ns_.store(t_trigger_ns.ns(), std::memory_order_relaxed);
  inc_pending_.store(true, std::memory_order_release);
}

std::uint64_t FlightRecorder::drop_count() const noexcept
{
  return drop_count_.load(std::memory_order_relaxed);
}

std::uint64_t FlightRecorder::io_error_count() const noexcept
{
  return io_error_count_.load(std::memory_order_relaxed);
}
// RT_HOT_END

bool FlightRecorder::open_new_segment(types::CoreTimeNs t_ns) noexcept
{
  const std::string path = seg_path(cfg_.output_dir, "seg", seg_count_);
  if (
    writer_.open(path, cfg_.boot_header, kChannels.data(), kChannels.size()) !=
    types::ErrorCode::kOk) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    return false;
  }
  cur_seg_path_ = path;
  seg_start_ns_ = last_fsync_ns_ = t_ns;
  seg_has_time_ = false;
  ++seg_count_;
  return true;
}

bool FlightRecorder::write_msg(
  std::uint16_t ch, std::int64_t t_ns, const void * ptr, std::size_t len) noexcept
{
  if (!writer_.is_open() || !writer_.write_message(ch, msg_seq_++, t_ns, ptr, len)) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    return false;
  }
  return true;
}

std::size_t FlightRecorder::drain_once(types::CoreTimeNs now_ns) noexcept
{
  if (!active_.load(std::memory_order_acquire)) {
    return 0U;
  }
  std::size_t count = 0U;
  LogRecord rec{};
  while (queue_.try_pop(rec) == types::ErrorCode::kOk) {
    const bool time_due = seg_has_time_ && (rec.t_ns.ns() - seg_start_ns_.ns()) >= cfg_.seg_max_ns;
    if (writer_.bytes_written() >= cfg_.seg_max_bytes || time_due) {
      (void)open_new_segment(rec.t_ns);
    }
    if (!seg_has_time_) {
      seg_start_ns_ = rec.t_ns;
      seg_has_time_ = true;
    }
    (void)write_msg(rec.channel, rec.t_ns.ns(), rec.data.data(), rec.len);
    tier2_ring_[tier2_head_] = rec;
    tier2_head_ = (tier2_head_ + 1U) % cfg_.tier2_ring_cap;
    tier2_count_ = (tier2_count_ < cfg_.tier2_ring_cap) ? (tier2_count_ + 1U) : cfg_.tier2_ring_cap;
    ++count;
  }
  T1Checkpoint cp{};
  while (ckpt_queue_.try_pop(cp) == types::ErrorCode::kOk) {
    (void)write_msg(
      static_cast<std::uint16_t>(LogChannel::kCheckpoint), cp.t_ns.ns(), &cp, sizeof(cp));
    ckpt_ring_[ckpt_head_] = cp;
    ckpt_head_ = (ckpt_head_ + 1U) % kTier2CkptCount;
    ckpt_count_ = (ckpt_count_ < kTier2CkptCount) ? (ckpt_count_ + 1U) : kTier2CkptCount;
    ++count;
  }
  if (writer_.is_open() && (now_ns.ns() - last_fsync_ns_.ns()) >= cfg_.fsync_ns) {
    (void)flush_and_fsync();
    last_fsync_ns_ = now_ns;
  }
  const auto win_after = sec_to_ns(params::kTier2WindowAfter.value);
  if (
    inc_pending_.load(std::memory_order_acquire) &&
    now_ns.ns() >= (inc_trigger_ns_.load(std::memory_order_relaxed) + win_after)) {
    (void)dump_incident(types::CoreTimeNs{inc_trigger_ns_.load(std::memory_order_relaxed)});
    inc_pending_.store(false, std::memory_order_release);
  }
  return count;
}

bool FlightRecorder::flush_and_fsync() noexcept
{
  if (!writer_.is_open()) {
    return false;
  }
  if (!writer_.fsync()) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    return false;
  }
  return true;
}

bool FlightRecorder::dump_incident(types::CoreTimeNs trig_ns) noexcept
{
  const std::string path = seg_path(cfg_.output_dir + "/incidents", "inc", inc_count_);
  const IncidentMeta inc{inc_reason_.load(std::memory_order_relaxed), trig_ns.ns()};
  McapWriter inc_writer;
  if (
    inc_writer.open(path, cfg_.boot_header, kChannels.data(), kChannels.size(), &inc) !=
    types::ErrorCode::kOk) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    return false;
  }
  const auto wb = sec_to_ns(params::kTier2WindowBefore.value);
  const auto wa = sec_to_ns(params::kTier2WindowAfter.value);
  const std::size_t r_start = (tier2_count_ == cfg_.tier2_ring_cap) ? tier2_head_ : 0U;
  std::uint32_t seq = 0U;
  bool ok = true;
  for (std::size_t idx = 0U; idx < tier2_count_; ++idx) {
    const LogRecord & r = tier2_ring_[(r_start + idx) % cfg_.tier2_ring_cap];
    if (r.t_ns.ns() >= (trig_ns.ns() - wb) && r.t_ns.ns() <= (trig_ns.ns() + wa)) {
      ok = inc_writer.write_message(r.channel, seq++, r.t_ns.ns(), r.data.data(), r.len) && ok;
    }
  }
  const std::size_t c_start = (ckpt_count_ == kTier2CkptCount) ? ckpt_head_ : 0U;
  const auto cp_ch = static_cast<std::uint16_t>(LogChannel::kCheckpoint);
  for (std::size_t idx = 0U; idx < ckpt_count_; ++idx) {
    const T1Checkpoint & cp = ckpt_ring_[(c_start + idx) % kTier2CkptCount];
    if (cp.t_ns.ns() >= (trig_ns.ns() - wb) && cp.t_ns.ns() <= (trig_ns.ns() + wa)) {
      ok = inc_writer.write_message(cp_ch, seq++, cp.t_ns.ns(), &cp, sizeof(cp)) && ok;
    }
  }
  ok = inc_writer.close() && ok;
  if (!ok) {
    io_error_count_.fetch_add(1U, std::memory_order_relaxed);
    return false;
  }
  last_inc_ns_.store(trig_ns.ns(), std::memory_order_release);
  has_inc_.store(true, std::memory_order_release);
  ++inc_count_;
  return true;
}

std::uint32_t FlightRecorder::enforce_quota() noexcept
{
  const std::string inc_dir = cfg_.output_dir + "/incidents";
  std::uint64_t seg_b = scan_mcap_dir(cfg_.output_dir, cur_seg_path_, nullptr);
  std::uint64_t inc_b = scan_mcap_dir(inc_dir, "", nullptr), total = seg_b + inc_b;
  std::uint32_t del = 0U;
  if (cfg_.fifo_bytes > 0U && total >= cfg_.fifo_bytes) {
    del += prune_dir(cfg_.output_dir, total, cfg_.fifo_bytes, cur_seg_path_);
  }
  inc_cap_warn_ = (cfg_.incident_cap_bytes > 0U && inc_b >= cfg_.incident_cap_bytes);
  if (inc_cap_warn_) {
    del += prune_dir(inc_dir, inc_b, cfg_.incident_cap_bytes, "");
  }
  return del;
}

}  // namespace uav_odom::log
