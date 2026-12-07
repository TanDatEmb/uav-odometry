// Regression tests for FlightRecorder M16 fixes: restart, 30s ring, ckpt, info pkt, T2/retry.
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "fr_test_util.hpp"
#include "odom_core/log/flight_recorder.hpp"
#include "odom_core/types/icd_structs.hpp"
#include "odom_core/types/params_generated.hpp"

namespace
{

using namespace fr_util;
using namespace uav_odom::log;
using uav_odom::types::CoreTimeNs;
using uav_odom::types::ErrorCode;

TEST(M16FlightRecorder, Default30sRetentionAndRamBudget)
{
  TmpDir dir("30s");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);
  EXPECT_EQ(rec->allocated_tier2_ram_bytes(), FlightRecorder::full_tier2_ram_bytes());
  const double mb_si = static_cast<double>(rec->allocated_tier2_ram_bytes()) / 1.0e6;  // M15: MB
  EXPECT_LE(mb_si, uav_odom::params::kTier2RamMax.value);

  const std::array<std::uint8_t, 16> imu{0x11U};
  for (int idx = 0; idx <= 7000; ++idx) {
    const std::int64_t t_ns = static_cast<std::int64_t>(idx + 200) * 5'000'000LL;  // 1s..36s
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu, CoreTimeNs{t_ns}, imu.data(), imu.size()),
      ErrorCode::kOk);
    if ((idx % 32) == 31) {
      while (rec->drain_once(CoreTimeNs{t_ns}) > 0U) {
      }
    }
    if (idx == 4800) {  // t = 25.0s -> window [5.0s, 35.0s] -> 6001 IMU samples
      rec->request_incident(5U, CoreTimeNs{t_ns});
    }
  }
  EXPECT_TRUE(rec->stop());
  const auto msgs = read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap");
  std::size_t imu_cnt = 0U;
  for (const auto & m : msgs) {
    if (m.channel == static_cast<std::uint16_t>(LogChannel::kTier2Imu)) {
      ++imu_cnt;
      EXPECT_GE(m.log_time_ns, 5'000'000'000LL);
      EXPECT_LE(m.log_time_ns, 35'000'000'000LL);
    }
  }
  EXPECT_EQ(imu_cnt, 6001U);
}

TEST(M16FlightRecorder, RestartPreservesExistingFiles)
{
  TmpDir dir("restart");
  const std::array<std::uint8_t, 8> p{1U, 2U};
  for (int run = 0; run < 2; ++run) {
    auto rec = std::make_unique<FlightRecorder>();
    RecorderConfig cfg{};
    cfg.output_dir = dir.path().string();
    cfg.boot_header = valid_hdr();
    cfg.tier2_rec_cap = 128U;
    cfg.tier2_ckpt_cap = 2U;
    ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);
    const std::int64_t t_trig = 5'000'000'000LL;
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{t_trig}, p.data(), p.size()),
      ErrorCode::kOk);
    rec->request_incident(1U, CoreTimeNs{t_trig});
    EXPECT_TRUE(rec->stop());
  }
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "seg_0000.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "seg_0001.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "incidents" / "inc_0000.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "incidents" / "inc_0001.mcap"));
}

TEST(M16FlightRecorder, CheckpointPersistsOosmAndPriors)
{
  TmpDir dir("ckpt_oosm");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  auto cp = std::make_unique<T1Checkpoint>();
  cp->t_ns = CoreTimeNs{10'000'000'000LL};
  cp->pending_ack_count = 2U;
  cp->pending_priors[0].scan_id = 101U;
  cp->pending_priors[1].scan_id = 202U;
  cp->oosm_bytes = 128U;
  for (std::size_t idx = 0U; idx < 128U; ++idx) {
    cp->oosm_blob[idx] = static_cast<std::uint8_t>((idx * 7U) & 0xFFU);
  }
  ASSERT_EQ(rec->try_push_checkpoint(*cp), ErrorCode::kOk);
  rec->request_incident(4U, CoreTimeNs{10'000'000'000LL});
  EXPECT_TRUE(rec->stop());

  for (const auto & f :
       {dir.path() / "seg_0000.mcap", dir.path() / "incidents" / "inc_0000.mcap"}) {
    const auto msgs = read_mcap_msgs(f);
    ASSERT_EQ(msgs.size(), 1U);
    ASSERT_LT(msgs[0].payload.size(), sizeof(T1Checkpoint));
    auto out = std::make_unique<T1Checkpoint>();
    std::memcpy(out.get(), msgs[0].payload.data(), msgs[0].payload.size());
    EXPECT_EQ(out->pending_ack_count, 2U);
    EXPECT_EQ(out->pending_priors[1].scan_id, 202U);
    EXPECT_EQ(out->oosm_bytes, 128U);
    EXPECT_EQ(out->oosm_blob[127], static_cast<std::uint8_t>((127U * 7U) & 0xFFU));
  }
}

TEST(M16FlightRecorder, LogsCompleteLidarInfoPacket)
{
  TmpDir dir("info_pkt");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  uav_odom::types::LidarInfoPacket pkt{};
  pkt.scan_id = 99U;
  pkt.lambda_mat[0] = 3.14159;
  pkt.lambda_mat[uav_odom::types::kInfoMatSize - 1U] = -2.5;
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT2, LogChannel::kTier2Scan, CoreTimeNs{2'000'000'000LL}, &pkt, sizeof(pkt)),
    ErrorCode::kOk);
  rec->request_incident(6U, CoreTimeNs{2'000'000'000LL});
  EXPECT_TRUE(rec->stop());

  const auto msgs = read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap");
  ASSERT_EQ(msgs.size(), 1U);
  ASSERT_EQ(msgs[0].payload.size(), sizeof(uav_odom::types::LidarInfoPacket));
  uav_odom::types::LidarInfoPacket out{};
  std::memcpy(&out, msgs[0].payload.data(), sizeof(out));
  EXPECT_EQ(out.scan_id, 99U);
  EXPECT_DOUBLE_EQ(out.lambda_mat[uav_odom::types::kInfoMatSize - 1U], -2.5);
}

TEST(M16FlightRecorder, Tier2RawExcludedFromNormalDisk)
{
  TmpDir dir("tier2_only");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{9U};
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{1'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT2, LogChannel::kTier2Imu, CoreTimeNs{1'500'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT2, LogChannel::kTier2Scan, CoreTimeNs{2'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  rec->request_incident(2U, CoreTimeNs{2'000'000'000LL});
  EXPECT_TRUE(rec->stop());

  const auto seg_msgs = read_mcap_msgs(dir.path() / "seg_0000.mcap");
  EXPECT_EQ(seg_msgs.size(), 1U);
  EXPECT_EQ(seg_msgs[0].channel, static_cast<std::uint16_t>(LogChannel::kT1));
  EXPECT_EQ(read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap").size(), 3U);
}

TEST(M16FlightRecorder, BoundedDrainDoesNotStarveFsync)
{
  TmpDir dir("bounded");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 256U;
  cfg.tier2_ckpt_cap = 2U;
  cfg.max_drain_batch = 8U;
  cfg.fsync_ns = 100'000'000LL;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{3U};
  for (int idx = 1; idx <= 40; ++idx) {
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1,
        CoreTimeNs{static_cast<std::int64_t>(idx) * 1'000'000LL}, p.data(), p.size()),
      ErrorCode::kOk);
  }
  rec->request_incident(8U, CoreTimeNs{50'000'000LL});
  EXPECT_EQ(rec->drain_once(CoreTimeNs{10'500'000'000LL}), 8U);
  EXPECT_EQ(rec->incident_count(), 0U);
  for (int step = 0; step < 4; ++step) {
    EXPECT_EQ(rec->drain_once(CoreTimeNs{10'600'000'000LL + (step * 100'000'000LL)}), 8U);
  }
  for (int step = 4; step < 8; ++step) {
    EXPECT_EQ(rec->drain_once(CoreTimeNs{10'600'000'000LL + (step * 100'000'000LL)}), 0U);
  }
  EXPECT_EQ(rec->incident_count(), 1U);
  EXPECT_EQ(rec->io_error_count(), 0U);
  EXPECT_TRUE(rec->stop());
  EXPECT_EQ(read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap").size(), 40U);
}

TEST(M16FlightRecorder, RetriesIncidentDumpAfterFailure)
{
  TmpDir dir("retry_inc");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{5U};
  for (int idx = 1; idx <= 4; ++idx) {
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu,
        CoreTimeNs{static_cast<std::int64_t>(idx) * 500'000'000LL}, p.data(), p.size()),
      ErrorCode::kOk);
  }
  rec->request_incident(9U, CoreTimeNs{2'000'000'000LL});
  const auto inc_path = dir.path() / "incidents" / "inc_0000.mcap";
  std::filesystem::create_directory(inc_path);
  EXPECT_EQ(rec->drain_once(CoreTimeNs{15'000'000'000LL}), 4U);
  EXPECT_EQ(rec->io_error_count(), 1U);
  EXPECT_EQ(rec->incident_count(), 0U);

  std::filesystem::remove(inc_path);
  EXPECT_EQ(rec->drain_once(CoreTimeNs{15'100'000'000LL}), 0U);
  EXPECT_EQ(rec->incident_count(), 1U);
  EXPECT_TRUE(std::filesystem::is_regular_file(inc_path));
  EXPECT_EQ(read_mcap_msgs(inc_path).size(), 4U);
  EXPECT_FALSE(rec->stop());
}

TEST(M16FlightRecorder, RetriesOpenAfterFailedRotation)
{
  TmpDir dir("retry_rot");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.seg_max_bytes = 200U;
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const auto blocker = dir.path() / "seg_0001.mcap";
  std::filesystem::create_directory(blocker);
  const std::array<std::uint8_t, 32> p{4U};
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{1'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  (void)rec->drain_once(CoreTimeNs{1'000'000'000LL});
  EXPECT_EQ(rec->io_error_count(), 1U);

  std::filesystem::remove(blocker);
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{2'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  (void)rec->drain_once(CoreTimeNs{2'000'000'000LL});
  EXPECT_EQ(rec->segment_count(), 2U);
  EXPECT_TRUE(std::filesystem::is_regular_file(blocker));
  EXPECT_FALSE(rec->stop());
  EXPECT_EQ(read_mcap_msgs(blocker).size(), 1U);
}

TEST(M16FlightRecorder, IncidentCompletesUnderBacklog)
{
  TmpDir dir("backlog");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 4096U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{7U};
  auto push = [&](int idx) {
    const CoreTimeNs t{static_cast<std::int64_t>(idx) * 100'000'000LL};
    ASSERT_EQ(
      rec->try_push_record(ProducerLane::kT2, LogChannel::kTier2Imu, t, p.data(), p.size()),
      ErrorCode::kOk);
    if (idx == 250) {
      rec->request_incident(7U, t);
    }
  };
  int next = 0;
  for (; next < 128; ++next) {
    push(next);
  }
  for (; next < 768; next += 64) {  // queue never empties: 128 backlog stays between drains
    for (int off = 0; off < 64; ++off) {
      push(next + off);
    }
    (void)rec->drain_once(CoreTimeNs{static_cast<std::int64_t>(next + 63) * 100'000'000LL});
  }
  EXPECT_EQ(rec->incident_count(), 1U);
  const auto msgs = read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap");
  ASSERT_EQ(msgs.size(), 301U);
  EXPECT_EQ(msgs.front().log_time_ns, 5'000'000'000LL);
  EXPECT_EQ(msgs.back().log_time_ns, 35'000'000'000LL);
  EXPECT_TRUE(rec->stop());
}

TEST(M16FlightRecorder, IncidentKeepsCheckpointAtWindowStart)
{
  TmpDir dir("ckpt_base");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 128U;
  cfg.tier2_ckpt_cap = 7U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  auto cp = std::make_unique<T1Checkpoint>();
  const std::array<std::uint8_t, 8> p{3U};
  for (int sec = 1; sec <= 40; ++sec) {
    const CoreTimeNs t{static_cast<std::int64_t>(sec) * 1'000'000'000LL};
    ASSERT_EQ(
      rec->try_push_record(ProducerLane::kT2, LogChannel::kTier2Imu, t, p.data(), p.size()),
      ErrorCode::kOk);
    if ((sec % 5) == 0 && sec <= 35) {
      cp->t_ns = t;
      ASSERT_EQ(rec->try_push_checkpoint(*cp), ErrorCode::kOk);
    }
    if (sec == 27) {
      rec->request_incident(8U, t);  // window [7 s, 37 s]; replay base is the 5 s checkpoint
    }
    (void)rec->drain_once(t);
  }
  EXPECT_EQ(rec->incident_count(), 1U);
  std::size_t ckpts = 0U, imus = 0U;
  std::int64_t first_ckpt = -1, first_imu = -1;
  for (const auto & m : read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap")) {
    const bool is_ck = m.channel == static_cast<std::uint16_t>(LogChannel::kCheckpoint);
    ckpts += is_ck ? 1U : 0U;
    imus += is_ck ? 0U : 1U;
    std::int64_t & first = is_ck ? first_ckpt : first_imu;
    first = (first < 0) ? m.log_time_ns : first;
  }
  EXPECT_EQ(first_ckpt, 5'000'000'000LL);
  EXPECT_EQ(first_imu, 5'000'000'000LL);
  EXPECT_EQ(ckpts, 7U);
  EXPECT_EQ(imus, 33U);
  EXPECT_TRUE(rec->stop());
}

}  // namespace
