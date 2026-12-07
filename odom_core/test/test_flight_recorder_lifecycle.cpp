// Stop/restart lifecycle tests for FlightRecorder after failed incident exports (issue #29).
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

TEST(FlightRecorderInteraction, StopClosesAbandonedIncident)
{
  TmpDir dir("stop_abandon");
  FlightRecorder rec;
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  cfg.max_drain_batch = 1U;
  ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);
  const std::array<std::uint8_t, 8> payload{5U};
  for (int idx = 1; idx <= 4; ++idx) {
    ASSERT_EQ(
      rec.try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu,
        CoreTimeNs{static_cast<std::int64_t>(idx) * 500'000'000LL}, payload.data(), payload.size()),
      ErrorCode::kOk);
  }
  rec.request_incident(9U, CoreTimeNs{2'000'000'000LL});
  g_incident_fsyncs = 0;
  g_fail_nth_incident_fsync = 2;  // header sync ok, first close sync fails
  EXPECT_FALSE(rec.stop());
  g_fail_nth_incident_fsync = -1;
  EXPECT_EQ(open_incident_fds(), 0) << "stop() left an incident writer open";
}

TEST(FlightRecorderInteraction, RestartDropsStaleQueuedRecords)
{
  TmpDir old_dir("restart_old"), new_dir("restart_new");
  FlightRecorder rec;
  RecorderConfig cfg{};
  cfg.output_dir = old_dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  cfg.max_drain_batch = 1U;
  ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);
  const std::array<std::uint8_t, 8> payload{5U};
  auto push = [&](std::int64_t t_ns) {
    ASSERT_EQ(
      rec.try_push_record(
        ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{t_ns}, payload.data(), payload.size()),
      ErrorCode::kOk);
  };
  push(500'000'000LL);
  push(1'000'000'000LL);
  (void)rec.drain_once(CoreTimeNs{1'000'000'000LL});  // 1 record per call and lane
  (void)rec.drain_once(CoreTimeNs{1'000'000'000LL});
  rec.request_incident(9U, CoreTimeNs{2'000'000'000LL});
  g_incident_fsyncs = 0;
  (void)rec.drain_once(CoreTimeNs{13'000'000'000LL});  // opens the incident, exports 1 of 2
  for (int idx = 0; idx < 3; ++idx) {
    push(13'000'000'000LL + idx);  // still queued when stop() starts
  }
  g_fail_nth_incident_fsync = 2;  // the close sync of that incident fails inside stop()
  EXPECT_FALSE(rec.stop());
  g_fail_nth_incident_fsync = -1;
  cfg.output_dir = new_dir.path().string();
  ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);
  EXPECT_TRUE(rec.stop());
  EXPECT_EQ(count_channel(new_dir.path(), "seg_", LogChannel::kT1), 0U)
    << "records queued before the failed stop leaked into the new session";
}

// Lifecycle matrix (issue #29 escalation): every incident fsync position x record count x
// "incident already open at stop()", then a restart. Invariants after the restart: no writer or
// descriptor left from the old session, no old record in the new files, and a new incident holds
// only new-session records.
TEST(FlightRecorderInteraction, StopRestartMatrixKeepsSessionsApart)
{
  const std::array<std::uint8_t, 8> payload{5U};
  int cases = 0;
  for (int fail_nth = 1; fail_nth <= 6; ++fail_nth) {
    for (int records = 1; records <= 5; ++records) {
      for (int open_first = 0; open_first <= 1; ++open_first) {
        TmpDir old_dir("mx_old"), new_dir("mx_new");
        FlightRecorder rec;
        RecorderConfig cfg{};
        cfg.output_dir = old_dir.path().string();
        cfg.boot_header = valid_hdr();
        cfg.tier2_rec_cap = 64U;
        cfg.tier2_ckpt_cap = 2U;
        cfg.max_drain_batch = 1U;
        ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);
        for (int idx = 1; idx <= records; ++idx) {
          ASSERT_EQ(
            rec.try_push_record(
              ProducerLane::kT1, LogChannel::kT1,
              CoreTimeNs{static_cast<std::int64_t>(idx) * 100'000'000LL}, payload.data(), 8U),
            ErrorCode::kOk);
        }
        rec.request_incident(1U, CoreTimeNs{1'000'000'000LL});
        g_incident_fsyncs = 0;
        g_fail_nth_incident_fsync = fail_nth;
        if (open_first != 0) {
          for (int step = 0; step < 4; ++step) {
            (void)rec.drain_once(CoreTimeNs{20'000'000'000LL});
          }
          for (int idx = 0; idx < 3; ++idx) {  // still queued when stop() starts
            (void)rec.try_push_record(
              ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{20'000'000'000LL + idx},
              payload.data(), 8U);
          }
        }
        (void)rec.stop();
        g_fail_nth_incident_fsync = -1;
        ASSERT_EQ(open_incident_fds(), 0) << "nth=" << fail_nth << " n=" << records;
        cfg.output_dir = new_dir.path().string();
        ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);
        ASSERT_EQ(
          rec.try_push_record(
            ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{50'000'000'000LL}, payload.data(), 8U),
          ErrorCode::kOk);
        rec.request_incident(2U, CoreTimeNs{50'000'000'000LL});
        EXPECT_TRUE(rec.stop()) << "nth=" << fail_nth << " n=" << records << " open=" << open_first;
        EXPECT_EQ(count_channel(new_dir.path(), "seg_", LogChannel::kT1), 1U)
          << "old records in new segment: nth=" << fail_nth << " n=" << records;
        const auto inc = read_mcap_msgs(new_dir.path() / "incidents" / "inc_0000.mcap");
        EXPECT_EQ(inc.size(), 1U) << "new incident content: nth=" << fail_nth << " n=" << records;
        ++cases;
      }
    }
  }
  EXPECT_EQ(cases, 60);
}

TEST(FlightRecorderInteraction, SecondIncidentAfterCooldown)
{
  TmpDir dir("two_incidents");
  FlightRecorder rec;
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 256U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);
  const std::array<std::uint8_t, 8> payload{1U};
  for (int sec = 1; sec <= 90; ++sec) {
    const CoreTimeNs now{static_cast<std::int64_t>(sec) * 1'000'000'000LL};
    ASSERT_EQ(
      rec.try_push_record(ProducerLane::kT2, LogChannel::kTier2Imu, now, payload.data(), 8U),
      ErrorCode::kOk);
    if (sec == 20 || sec == 60) {
      rec.request_incident(1U, now);  // 40 s apart: outside the 30 s cooldown
    }
    (void)rec.drain_once(now);
  }
  // Both requests must be served: claim released and pending cleared, in that order.
  EXPECT_EQ(rec.incident_count(), 2U);
  EXPECT_TRUE(rec.stop());
}
}  // namespace
