// Tests for FlightRecorder (M16, F16, BDG-05, ADR-0001): RAM budget, quota, incident, concurrency, kill -9.
#include <gtest/gtest.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "fr_test_util.hpp"
#include "odom_core/log/flight_recorder.hpp"
#include "odom_core/types/params_generated.hpp"

namespace
{

using namespace uav_odom::log;
using TempDir = fr_util::TmpDir;
using uav_odom::types::CoreTimeNs;
using uav_odom::types::ErrorCode;

BootHeader valid_boot_header() { return fr_util::valid_hdr(); }
std::uint64_t read_u64_le(const std::uint8_t * ptr) { return fr_util::u64_le(ptr); }
std::uint16_t read_u16_le(const std::uint8_t * ptr) { return fr_util::u16_le(ptr); }

std::vector<std::uint8_t> read_file_bytes(const std::filesystem::path & p)
{
  std::ifstream in(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

TEST(M16FlightRecorder, Tier2RamBudgetWithin128Mb)
{
  const std::size_t ram_bytes = FlightRecorder::full_tier2_ram_bytes();
  const double ram_mib = static_cast<double>(ram_bytes) / (1024.0 * 1024.0);
  EXPECT_EQ(sizeof(uav_odom::types::LidarInfoPacket), 520U);
  EXPECT_LE(ram_mib, uav_odom::params::kTier2RamMax.value);
}

TEST(M16FlightRecorder, RejectsBadBootHeaderAndFsync)
{
  TempDir dir("bad_hdr");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_boot_header();
  cfg.boot_header.lidar_serial.clear();
  EXPECT_EQ(rec->start(cfg), ErrorCode::kBootHeaderInvalid);

  cfg.boot_header = valid_boot_header();
  cfg.boot_header.origin_gamma_mps2 = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(rec->start(cfg), ErrorCode::kBootHeaderInvalid);

  cfg.boot_header = valid_boot_header();
  cfg.fsync_ns = static_cast<std::int64_t>(uav_odom::params::kTFsyncMax.value * 1.0e9) + 1;
  EXPECT_EQ(rec->start(cfg), ErrorCode::kOutOfRange);
}

TEST(M16FlightRecorder, DropCountNonBlockingWhenFull)
{
  TempDir dir("drop");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_boot_header();
  cfg.tier2_rec_cap = 256U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 16> payload{1U, 2U, 3U};
  for (std::size_t idx = 0U; idx < kLogQueueCap; ++idx) {
    EXPECT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{static_cast<std::int64_t>(idx + 1U)},
        payload.data(), payload.size()),
      ErrorCode::kOk);
  }
  for (int extra = 0; extra < 5; ++extra) {
    EXPECT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{9999 + extra}, payload.data(),
        payload.size()),
      ErrorCode::kQueueFull);
  }
  EXPECT_EQ(rec->drop_count(), 5U);
  EXPECT_TRUE(rec->stop());
}

TEST(M16FlightRecorder, CheckpointAndIncidentDumpWindow)
{
  TempDir dir("incident");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_boot_header();
  cfg.tier2_rec_cap = 128U;
  cfg.tier2_ckpt_cap = 4U;
  cfg.incident_cap_bytes = 200U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> buf{0xAAU, 0xBBU};
  for (int sec = 1; sec <= 25; ++sec) {
    const std::int64_t t_ns = static_cast<std::int64_t>(sec) * 1'000'000'000LL;
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu, CoreTimeNs{t_ns}, buf.data(), buf.size()),
      ErrorCode::kOk);
    if (sec == 20) {
      auto cp = std::make_unique<T1Checkpoint>();
      cp->t_ns = CoreTimeNs{t_ns};
      cp->x_hat[0] = 4.25;
      cp->pending_ack_count = 1U;
      cp->pending_priors[0].scan_id = 77U;
      cp->oosm_bytes = 64U;
      cp->oosm_blob[63] = 0x5AU;
      cp->oosm_crc32 = 0x12345678U;
      ASSERT_EQ(rec->try_push_checkpoint(*cp), ErrorCode::kOk);
    }
    (void)rec->drain_once(CoreTimeNs{t_ns});
  }
  rec->request_incident(7U, CoreTimeNs{25'000'000'000LL});
  // Second trigger within 30 s cooldown must be ignored.
  rec->request_incident(9U, CoreTimeNs{26'000'000'000LL});

  for (int sec = 26; sec <= 36; ++sec) {
    const std::int64_t t_ns = static_cast<std::int64_t>(sec) * 1'000'000'000LL;
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu, CoreTimeNs{t_ns}, buf.data(), buf.size()),
      ErrorCode::kOk);
    (void)rec->drain_once(CoreTimeNs{t_ns});
  }
  EXPECT_EQ(rec->incident_count(), 1U);
  EXPECT_EQ(rec->io_error_count(), 0U);
  const auto inc_file = dir.path() / "incidents" / "inc_0000.mcap";
  ASSERT_TRUE(std::filesystem::exists(inc_file));
  const auto inc_raw = read_file_bytes(inc_file);
  bool found_ckpt = false;
  std::size_t off = 8U;
  while (off + 9U <= inc_raw.size()) {
    const std::uint8_t op = inc_raw[off];
    const std::uint64_t len = read_u64_le(&inc_raw[off + 1U]);
    off += 9U;
    ASSERT_LE(off + len, inc_raw.size());
    if (
      op == 0x05U && len > 22U &&
      read_u16_le(&inc_raw[off]) == static_cast<std::uint16_t>(LogChannel::kCheckpoint)) {
      const std::size_t msg_len = static_cast<std::size_t>(len - 22U);
      ASSERT_LT(msg_len, sizeof(T1Checkpoint));
      auto decoded = std::make_unique<T1Checkpoint>();
      std::memcpy(decoded.get(), &inc_raw[off + 22U], msg_len);
      EXPECT_DOUBLE_EQ(decoded->x_hat[0], 4.25);
      EXPECT_EQ(decoded->pending_priors[0].scan_id, 77U);
      EXPECT_EQ(decoded->oosm_blob[63], 0x5AU);
      found_ckpt = true;
    }
    off += len;
  }
  EXPECT_TRUE(found_ckpt);
  EXPECT_GT(rec->enforce_quota(), 0U);
  EXPECT_TRUE(rec->incident_cap_warn());
  EXPECT_TRUE(rec->stop());
}

TEST(M16FlightRecorder, RotatesQuotaProtectsIncidents)
{
  TempDir dir("quota");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_boot_header();
  cfg.seg_max_bytes = 900U;
  cfg.quota_bytes = 6000U;
  cfg.fifo_bytes = 2500U;
  cfg.incident_cap_bytes = 50000U;
  cfg.tier2_rec_cap = 256U;
  cfg.tier2_ckpt_cap = 4U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 200> big{};
  // Start at nonzero monotonic uptime (1000 s) to confirm no spurious seg_0000 rotation.
  const std::int64_t t_base = 1000'000'000'000LL;
  for (int idx = 0; idx < 40; ++idx) {
    const std::int64_t t_ns = t_base + (static_cast<std::int64_t>(idx) * 100'000'000LL);
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{t_ns}, big.data(), big.size()),
      ErrorCode::kOk);
    (void)rec->drain_once(CoreTimeNs{t_ns});
  }
  EXPECT_GE(rec->segment_count(), 2U);
  rec->request_incident(1U, CoreTimeNs{t_base + 4'000'000'000LL});
  (void)rec->drain_once(CoreTimeNs{t_base + 15'000'000'000LL});
  const std::uint32_t removed = rec->enforce_quota();
  EXPECT_GT(removed, 0U);
  EXPECT_FALSE(rec->incident_cap_warn());
  EXPECT_FALSE(std::filesystem::exists(dir.path() / "seg_0000.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "incidents" / "inc_0000.mcap"));
  EXPECT_TRUE(rec->stop());
}

TEST(M16FlightRecorder, ConcurrentLanesNoRace)
{
  TempDir dir("concurrent");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_boot_header();
  cfg.tier2_rec_cap = 512U;
  cfg.tier2_ckpt_cap = 4U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  std::atomic<int> done{0};
  std::thread t1([&]() {
    const std::array<std::uint8_t, 16> p{1U, 2U, 3U, 4U};
    auto cp = std::make_unique<T1Checkpoint>();
    for (int idx = 1; idx <= 200; ++idx) {
      const auto t = CoreTimeNs{static_cast<std::int64_t>(idx) * 50'000'000LL};
      (void)rec->try_push_record(ProducerLane::kT1, LogChannel::kT1, t, p.data(), p.size());
      if ((idx % 50) == 0) {
        cp->t_ns = t;
        (void)rec->try_push_checkpoint(*cp);
      }
      if (idx == 100) {
        rec->request_incident(3U, t);
      }
      std::this_thread::yield();
    }
    done.fetch_add(1, std::memory_order_release);
  });
  std::thread t2([&]() {
    const std::array<std::uint8_t, 16> p{5U, 6U, 7U, 8U};
    for (int idx = 1; idx <= 200; ++idx) {
      const auto t = CoreTimeNs{static_cast<std::int64_t>(idx) * 50'000'000LL};
      (void)rec->try_push_record(ProducerLane::kT2, LogChannel::kTier2Imu, t, p.data(), p.size());
      std::this_thread::yield();
    }
    done.fetch_add(1, std::memory_order_release);
  });

  std::int64_t clock_ns = 0;
  while (done.load(std::memory_order_acquire) < 2) {
    clock_ns += 200'000'000LL;
    (void)rec->drain_once(CoreTimeNs{clock_ns});
    std::this_thread::yield();
  }
  t1.join();
  t2.join();
  EXPECT_TRUE(rec->stop());
  EXPECT_EQ(rec->io_error_count(), 0U);
}

TEST(M16FlightRecorder, Kill9PreservesPreKillMcap)
{
  TempDir dir("sigkill");
  int pfd[2]{-1, -1};
  ASSERT_EQ(pipe(pfd), 0);
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    close(pfd[0]);
    auto rec = std::make_unique<FlightRecorder>();
    RecorderConfig cfg{};
    cfg.output_dir = dir.path().string();
    cfg.boot_header = valid_boot_header();
    cfg.tier2_rec_cap = 256U;
    cfg.tier2_ckpt_cap = 2U;
    if (rec->start(cfg) != ErrorCode::kOk) {
      _exit(2);
    }
    const std::array<std::uint8_t, 16> p{7U, 11U};
    (void)rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{2'000'000'000LL}, p.data(), p.size());
    (void)rec->drain_once(CoreTimeNs{2'000'000'000LL});
    if (!rec->flush_and_fsync()) {
      _exit(3);
    }
    const char ready = 'R';
    if (write(pfd[1], &ready, 1U) != 1) {
      _exit(4);
    }
    close(pfd[1]);
    pause();
    _exit(0);
  }
  close(pfd[1]);
  char ready = 0;
  ASSERT_EQ(read(pfd[0], &ready, 1U), 1);
  close(pfd[0]);
  ASSERT_EQ(ready, 'R');
  ASSERT_EQ(kill(child, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  EXPECT_TRUE(WIFSIGNALED(status));

  const auto raw = read_file_bytes(dir.path() / "seg_0000.mcap");
  ASSERT_GE(raw.size(), 64U);
  EXPECT_EQ(std::string(raw.begin(), raw.begin() + 8), std::string("\x89MCAP0\r\n", 8U));
  EXPECT_NE(std::string(raw.begin(), raw.end()).find("MID360S_001"), std::string::npos);
}

TEST(M16FlightRecorder, RestartShrinksRetainedRingCapacity)
{
  TempDir dir("shrink_ram");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig big{};
  big.output_dir = dir.path().string();
  big.boot_header = valid_boot_header();
  big.tier2_rec_cap = 64000U;
  big.tier2_ckpt_cap = 120U;
  ASSERT_EQ(rec->start(big), ErrorCode::kOk);
  EXPECT_GT(rec->allocated_tier2_ram_bytes(), FlightRecorder::full_tier2_ram_bytes());

  RecorderConfig def{};
  def.output_dir = dir.path().string();
  def.boot_header = valid_boot_header();
  ASSERT_EQ(rec->start(def), ErrorCode::kOk);
  EXPECT_EQ(rec->allocated_tier2_ram_bytes(), FlightRecorder::full_tier2_ram_bytes());
  EXPECT_TRUE(rec->stop());
}

TEST(M16FlightRecorder, IncrementalIncidentServicesFsync)
{
  TempDir dir("inc_fsync");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_boot_header();
  cfg.tier2_rec_cap = 256U;
  cfg.tier2_ckpt_cap = 2U;
  cfg.max_drain_batch = 16U;
  cfg.fsync_ns = 100'000'000LL;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{6U};
  for (int idx = 1; idx <= 96; ++idx) {
    const CoreTimeNs t{static_cast<std::int64_t>(idx) * 40'000'000LL};
    ASSERT_EQ(
      rec->try_push_record(ProducerLane::kT2, LogChannel::kTier2Imu, t, p.data(), p.size()),
      ErrorCode::kOk);
    if ((idx % 16) == 0) {
      (void)rec->drain_once(t);
    }
  }
  rec->request_incident(5U, CoreTimeNs{5'000'000'000LL});
  for (int step = 0; step < 3; ++step) {
    const CoreTimeNs now{15'050'000'000LL + (step * 50'000'000LL)};
    ASSERT_EQ(
      rec->try_push_record(ProducerLane::kT1, LogChannel::kT1, now, p.data(), p.size()),
      ErrorCode::kOk);
    EXPECT_EQ(rec->drain_once(now), 1U);
    EXPECT_EQ(rec->incident_count(), 0U);
  }
  const auto inc_path = dir.path() / "incidents" / "inc_0000.mcap";
  EXPECT_EQ(fr_util::read_mcap_msgs(inc_path).size(), 48U);
  for (int step = 3; step < 7; ++step) {
    EXPECT_EQ(rec->drain_once(CoreTimeNs{15'050'000'000LL + (step * 50'000'000LL)}), 0U);
  }
  EXPECT_EQ(rec->incident_count(), 1U);
  EXPECT_EQ(rec->io_error_count(), 0U);
  EXPECT_EQ(fr_util::read_mcap_msgs(inc_path).size(), 96U);
  EXPECT_TRUE(rec->stop());
}

}  // namespace
