// Combined-scenario and fault-injection tests for FlightRecorder (M16, issue #29 item C).
#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include "fr_fault_hooks.hpp"
#include "fr_test_util.hpp"
#include "odom_core/log/flight_recorder.hpp"

namespace
{
using namespace fr_util;
using namespace uav_odom::log;
using fr_fault::count_channel;
using fr_fault::open_incident_fds;
using uav_odom::types::CoreTimeNs;
using uav_odom::types::ErrorCode;
namespace fs = std::filesystem;

constexpr std::int64_t kTickNs = 100'000'000LL;  // 10 Hz drain loop
constexpr int kPerLanePerTick = 8;               // each lane pushes one max_drain_batch per tick

TEST(FlightRecorderInteraction, IncidentUnderLoadRotationQuota)
{
  TmpDir dir("interaction");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 5120U;  // holds the 30 s window: 301 ticks x 16 records = 4816
  cfg.tier2_ckpt_cap = 2U;
  cfg.max_drain_batch = kPerLanePerTick;
  cfg.seg_max_bytes = 1500U;  // rotates roughly every 4 ticks, i.e. faster than fsync_ns
  cfg.fsync_ns = 1'000'000'000LL;
  cfg.incident_cap_bytes = 50'000U;  // smaller than the incident being streamed
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> payload{0xA5U};
  const int trigger_tick = 450;  // window [25 s, 55 s] -> ticks 250..550
  int open_tick = -1, done_tick = -1, fsyncs_at_open = 0;
  std::size_t window_msgs = 0U;
  g_incident_fsyncs = 0;
  for (int tick = 0; tick < 1400 && done_tick < 0; ++tick) {
    const CoreTimeNs now{static_cast<std::int64_t>(tick) * kTickNs};
    for (int idx = 0; idx < kPerLanePerTick; ++idx) {
      (void)rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1, now, payload.data(), payload.size());
      (void)rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu, now, payload.data(), payload.size());
    }
    if (tick == trigger_tick) {
      rec->request_incident(3U, now);
    }
    (void)rec->drain_once(now);
    const auto inc = dir.path() / "incidents" / "inc_0000.mcap";
    if (open_tick < 0 && fs::exists(inc)) {
      open_tick = tick;
      fsyncs_at_open = g_incident_fsyncs.load();
    }
    if (rec->incident_count() == 1U) {
      done_tick = tick;
      window_msgs = read_mcap_msgs(inc).size();  // before quota prunes the closed file
    }
    (void)rec->enforce_quota();
  }
  ASSERT_GE(open_tick, 0);
  ASSERT_GE(done_tick, 0) << "incident never completed";
  EXPECT_EQ(window_msgs, 301U * 2U * kPerLanePerTick) << "unread window records were lost";
  EXPECT_EQ(rec->drop_count(), 0U) << "drain stalled and producers dropped records";
  EXPECT_GT(rec->tier2_gap_count(), 0U) << "scenario must exercise the ring-full path";
  const double export_s = static_cast<double>(done_tick - open_tick) * 0.1;
  const int expected_syncs = static_cast<int>(export_s) - 1;  // one per fsync_ns = 1 s
  EXPECT_GE(g_incident_fsyncs.load() - fsyncs_at_open, expected_syncs)
    << "incident fsync deadline postponed by segment rotation";
  EXPECT_EQ(rec->io_error_count(), 0U);
  EXPECT_TRUE(rec->stop());
  const std::size_t t1_logged = count_channel(dir.path(), "seg_", LogChannel::kT1);
  EXPECT_EQ(t1_logged, static_cast<std::size_t>(done_tick + 1) * kPerLanePerTick)
    << "Tier-1 telemetry must stay continuous during the incident export";
  std::printf(
    "[interaction] export %.1f s, tier2 gap %llu records, incident fsyncs %d\n", export_s,
    static_cast<unsigned long long>(rec->tier2_gap_count()), g_incident_fsyncs.load());
}

TEST(FlightRecorderInteraction, RamBudgetUsesSiMegabytes)
{
  TmpDir dir("ram_si");
  FlightRecorder rec;
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 210000U;  // 129,565,632 B: above 128 MB (SI) but below 128 MiB
  EXPECT_EQ(rec.start(cfg), ErrorCode::kOutOfRange);
}

TEST(FlightRecorderInteractionDeathTest, DirectoryReadErrorIsReportedNotFatal)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
    {
      TmpDir dir("readdir_eio");
      for (int idx = 0; idx < 4; ++idx) {
        std::ofstream(dir.path() / ("old_" + std::to_string(idx) + ".mcap")) << "x";
      }
      FlightRecorder rec;
      RecorderConfig cfg{};
      cfg.output_dir = dir.path().string();
      cfg.boot_header = valid_hdr();
      cfg.tier2_rec_cap = 64U;
      cfg.tier2_ckpt_cap = 2U;
      if (rec.start(cfg) != ErrorCode::kOk) {
        std::_Exit(3);
      }
      g_readdir_calls_until_fail = 3;  // 4th readdir call fails: the listing is partial
      (void)rec.enforce_quota();
      g_readdir_calls_until_fail = -1;
      std::_Exit(rec.io_error_count() > 0U ? 0 : 2);
    },
    ::testing::ExitedWithCode(0), "");
}

TEST(FlightRecorderInteractionDeathTest, StartRefusesWhenIndexScanFails)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
    {
      TmpDir dir("scan_eio");
      for (int idx = 0; idx < 3; ++idx) {
        std::ofstream(dir.path() / ("seg_000" + std::to_string(idx) + ".mcap")) << "keep";
      }
      FlightRecorder rec;
      RecorderConfig cfg{};
      cfg.output_dir = dir.path().string();
      cfg.boot_header = valid_hdr();
      cfg.tier2_rec_cap = 64U;
      cfg.tier2_ckpt_cap = 2U;
      g_readdir_calls_until_fail = 3;  // fails inside increment(): used to throw and abort
      const ErrorCode rc = rec.start(cfg);
      g_readdir_calls_until_fail = -1;
      // A partial scan would reuse seg_0000 and O_TRUNC an existing log.
      std::_Exit(rc != ErrorCode::kOk && fs::file_size(dir.path() / "seg_0000.mcap") == 4U ? 0 : 2);
    },
    ::testing::ExitedWithCode(0), "");
}

TEST(FlightRecorderInteractionDeathTest, MetadataErrorKeepsIncident)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
    {
      TmpDir dir("stat_eio");
      fs::create_directories(dir.path() / "incidents");
      const auto inc = dir.path() / "incidents" / "inc_0000.mcap";
      std::ofstream(inc) << "eleven byte";
      FlightRecorder rec;
      RecorderConfig cfg{};
      cfg.output_dir = dir.path().string();
      cfg.boot_header = valid_hdr();
      cfg.tier2_rec_cap = 64U;
      cfg.tier2_ckpt_cap = 2U;
      if (rec.start(cfg) != ErrorCode::kOk) {
        std::_Exit(3);
      }
      g_stat_mcap_until_fail = 0;  // first .mcap stat is the incident file's size
      const std::uint32_t pruned = rec.enforce_quota();
      g_stat_mcap_until_fail = -1;
      // file_size() error must not read as a full 3 GB incident quota.
      std::_Exit((pruned == 0U && fs::exists(inc) && rec.io_error_count() > 0U) ? 0 : 2);
    },
    ::testing::ExitedWithCode(0), "");
}

TEST(FlightRecorderInteractionDeathTest, StopEndsWhenIncidentCloseFails)
{
  GTEST_FLAG_SET(death_test_style, "threadsafe");
  EXPECT_EXIT(
    {
      alarm(10);  // a hung stop() dies on SIGALRM, which fails the expected exit code
      TmpDir dir("stop_eio");
      FlightRecorder rec;
      RecorderConfig cfg{};
      cfg.output_dir = dir.path().string();
      cfg.boot_header = valid_hdr();
      cfg.tier2_rec_cap = 64U;
      cfg.tier2_ckpt_cap = 2U;
      cfg.max_drain_batch = 1U;
      if (rec.start(cfg) != ErrorCode::kOk) {
        std::_Exit(3);
      }
      const std::uint8_t payload[8] = {5U};
      for (int idx = 1; idx <= 2; ++idx) {  // even count: the failing close lands in drain_step
        (void)rec.try_push_record(
          ProducerLane::kT2, LogChannel::kTier2Imu,
          CoreTimeNs{static_cast<std::int64_t>(idx) * 500'000'000LL}, payload, sizeof(payload));
      }
      rec.request_incident(9U, CoreTimeNs{2'000'000'000LL});
      g_fail_even_incident_fsync = true;
      const bool stopped_clean = rec.stop();
      std::_Exit(!stopped_clean ? 0 : 2);
    },
    ::testing::ExitedWithCode(0), "");
}

}  // namespace
