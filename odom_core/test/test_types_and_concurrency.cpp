#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <thread>
#include <type_traits>
#include <vector>

#include "odom_core/health/perf_counter.hpp"
#include "odom_core/types/frames.hpp"
#include "odom_core/types/icd_structs.hpp"
#include "odom_core/types/params_generated.hpp"
#include "odom_core/types/result.hpp"
#include "odom_core/types/seqlock.hpp"
#include "odom_core/types/spsc_queue.hpp"
#include "odom_core/types/timestamps.hpp"

namespace
{

using namespace uav_odom::types;
using uav_odom::health::PerfCounter;

TEST(M13Timestamps, SameDomainArithmeticAndValidity)
{
  constexpr CoreTimeNs t1{1'000'000};
  constexpr CoreTimeNs t2{1'500'000};
  constexpr DurationNs dt = t2 - t1;
  EXPECT_EQ(dt.ns(), 500'000);
  EXPECT_EQ((t1 + dt).ns(), t2.ns());
  EXPECT_EQ((t2 - dt).ns(), t1.ns());
  EXPECT_TRUE(t1.is_valid());
  EXPECT_FALSE(CoreTimeNs{0}.is_valid());
  EXPECT_LT(t1, t2);
  EXPECT_GT(t2, t1);
}

TEST(M1Frames, TransformCompositionRightToLeft)
{
  // 90 deg yaw about z: x -> y, y -> -x, z -> z.
  Transform<FrameO, FrameI> t_o_from_i{};
  t_o_from_i.r_mat = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
  t_o_from_i.t_m = Vec3<FrameO>{{10.0, 20.0, 3.0}};

  // 90 deg roll about x: y -> z, z -> -y.
  Transform<FrameI, FrameL> t_i_from_l{};
  t_i_from_l.r_mat = {1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0};
  t_i_from_l.t_m = Vec3<FrameI>{{0.1, -0.2, 0.05}};

  const Vec3<FrameL> p_in_l{{1.5, -2.5, 4.0}};
  const Vec3<FrameO> sequential = t_o_from_i * (t_i_from_l * p_in_l);
  const Vec3<FrameO> composed = (t_o_from_i * t_i_from_l) * p_in_l;

  EXPECT_NEAR(composed.x(), sequential.x(), 1e-12);
  EXPECT_NEAR(composed.y(), sequential.y(), 1e-12);
  EXPECT_NEAR(composed.z(), sequential.z(), 1e-12);
}

TEST(CoreResult, ErrorRangesAndResultValue)
{
  EXPECT_EQ(static_cast<std::uint16_t>(ErrorCode::kOk), 0x0000U);
  EXPECT_EQ(static_cast<std::uint16_t>(ErrorCode::kNotFinite) & 0xFF00U, 0x0100U);
  EXPECT_EQ(static_cast<std::uint16_t>(ErrorCode::kNotPosDef) & 0xFF00U, 0x0200U);
  EXPECT_EQ(static_cast<std::uint16_t>(ErrorCode::kQueueFull) & 0xFF00U, 0x0300U);
  EXPECT_EQ(static_cast<std::uint16_t>(ErrorCode::kParamMismatch) & 0xFF00U, 0x0400U);

  const Result<double> ok_val = Result<double>::ok(42.5);
  EXPECT_TRUE(ok_val.is_ok());
  EXPECT_FALSE(ok_val.is_err());
  EXPECT_DOUBLE_EQ(ok_val.value(), 42.5);
  EXPECT_DOUBLE_EQ(ok_val.value_or(0.0), 42.5);

  const Result<double> err_val = Result<double>::err(ErrorCode::kNotFinite);
  EXPECT_FALSE(err_val.is_ok());
  EXPECT_TRUE(err_val.is_err());
  EXPECT_EQ(err_val.error(), ErrorCode::kNotFinite);
  EXPECT_DOUBLE_EQ(err_val.value_or(-1.0), -1.0);
}

TEST(M15ParamsGenerated, ApprovedAndPlaceholderMetadata)
{
  using namespace uav_odom::params;
  EXPECT_DOUBLE_EQ(kHuberK.value, 1.345);
  EXPECT_EQ(kHuberK.status, ParamStatus::kDuyet);
  EXPECT_DOUBLE_EQ(kHuberConsistencyC.value, 0.8214);
  EXPECT_EQ(kGnssJamSpoofDetected.value, 3);
  EXPECT_EQ(kNBlind.status, ParamStatus::kTreo);
  EXPECT_EQ(kNBlind.value, 25);
  EXPECT_TRUE(kNBlind.has_range);
  EXPECT_EQ(kNBlind.min_val, 20);
  EXPECT_EQ(kNBlind.max_val, 25);
  EXPECT_EQ(kSVox.status, ParamStatus::kTreo);
  EXPECT_TRUE(kSVox.has_range);
  EXPECT_STREQ(kGravityModel, "wgs84_normal");
}

TEST(IcdStructs, TriviallyCopyableAndCompact)
{
  static_assert(std::is_trivially_copyable_v<ImuSample>);
  static_assert(std::is_trivially_copyable_v<ScanPoint>);
  static_assert(std::is_trivially_copyable_v<ScanFrame>);
  static_assert(std::is_trivially_copyable_v<LidarInfoPacket>);
  static_assert(std::is_trivially_copyable_v<LidarPosteriorAck>);
  static_assert(std::is_trivially_copyable_v<HealthSnapshot>);
  EXPECT_LE(sizeof(ScanPoint), 20U);
}

TEST(SpscQueueTest, FifoWraparoundAndBounds)
{
  SpscQueue<std::uint64_t, 8U> q;
  EXPECT_TRUE(q.empty());
  EXPECT_EQ(q.capacity(), 8U);

  std::uint64_t val = 0U;
  EXPECT_EQ(q.try_pop(val), ErrorCode::kEmpty);

  for (std::uint64_t i = 0U; i < 8U; ++i) {
    EXPECT_EQ(q.try_push(i), ErrorCode::kOk);
  }
  EXPECT_EQ(q.try_push(99U), ErrorCode::kQueueFull);
  EXPECT_EQ(q.size_approx(), 8U);

  for (std::uint64_t i = 0U; i < 8U; ++i) {
    EXPECT_EQ(q.try_pop(val), ErrorCode::kOk);
    EXPECT_EQ(val, i);
  }
  EXPECT_TRUE(q.empty());

  // Wraparound over 10,000 items.
  for (std::uint64_t i = 0U; i < 10'000U; ++i) {
    ASSERT_EQ(q.try_push(i), ErrorCode::kOk);
    ASSERT_EQ(q.try_pop(val), ErrorCode::kOk);
    ASSERT_EQ(val, i);
  }
}

TEST(SeqLockTest, SnapshotConsistencySingleThread)
{
  SeqLock<HealthSnapshot> lock;
  HealthSnapshot in{};
  in.t_pub_ns = CoreTimeNs{123'456'789};
  in.health_bits = 0x05U;
  in.lidar_mode = LidarModeState::kMaintain;
  in.lidar_quality = LidarQuality::kGood;
  in.ptp_offset_ms = 0.04;
  in.log_drop_count = 2U;

  HealthSnapshot out{};
  EXPECT_FALSE(lock.try_read(out));
  lock.write(in);
  EXPECT_EQ(lock.seq(), 2U);
  ASSERT_TRUE(lock.try_read(out));
  EXPECT_EQ(out.t_pub_ns.ns(), in.t_pub_ns.ns());
  EXPECT_EQ(out.health_bits, in.health_bits);
  EXPECT_EQ(out.lidar_mode, in.lidar_mode);
  EXPECT_DOUBLE_EQ(out.ptp_offset_ms, in.ptp_offset_ms);
  EXPECT_EQ(out.log_drop_count, in.log_drop_count);
}

TEST(PerfCounterTest, MinMaxMeanOverrunAndP99)
{
  PerfCounter perf{DurationNs{5'000'000}};  // 5 ms budget.
  for (int i = 1; i <= 100; ++i) {
    perf.record(DurationNs{static_cast<std::int64_t>(i) * 100'000});  // 0.1 ms .. 10.0 ms
  }
  const auto snap = perf.snapshot();
  EXPECT_EQ(snap.count, 100U);
  EXPECT_EQ(snap.overruns, 50U);
  EXPECT_EQ(snap.min_ns, 100'000);
  EXPECT_EQ(snap.max_ns, 10'000'000);
  EXPECT_NEAR(snap.mean_ns, 5'050'000.0, 1.0);
  EXPECT_GE(snap.p99_ns, 9'800'000);
  EXPECT_LE(snap.p99_ns, 10'000'000);

  perf.reset();
  const auto cleared = perf.snapshot();
  EXPECT_EQ(cleared.count, 0U);
  EXPECT_EQ(cleared.overruns, 0U);
}

TEST(ConcurrencyStress, SpscAndSeqLockMultiThreadAt10xRate)
{
  int duration_s = 1;
  if (const char * env = std::getenv("ODOM_STRESS_SECONDS"); env != nullptr) {
    const int parsed = std::atoi(env);
    if (parsed > 0) {
      duration_s = parsed;
    }
  }

  // 10x IMU rate (2000 Hz) + 10x LiDAR rate (100 Hz) + SeqLock 4 readers.
  const std::uint64_t imu_target = static_cast<std::uint64_t>(duration_s) * 2000U;
  const std::uint64_t lidar_target = static_cast<std::uint64_t>(duration_s) * 100U;

  auto imu_q = std::make_unique<SpscQueue<ImuSample, 256U>>();
  auto pkt_q = std::make_unique<SpscQueue<LidarInfoPacket, 32U>>();
  SeqLock<HealthSnapshot> health_lock;

  std::atomic<bool> done{false};
  std::atomic<std::uint64_t> torn_reads{0U};
  std::atomic<std::uint64_t> valid_reads{0U};

  const auto start_tp = std::chrono::steady_clock::now();
  const auto imu_period = std::chrono::microseconds(500);   // 2000 Hz (10x 200 Hz)
  const auto lidar_period = std::chrono::milliseconds(10);  // 100 Hz (10x 10 Hz)

  std::thread imu_prod([&]() {
    for (std::uint64_t seq = 1U; seq <= imu_target; ++seq) {
      ImuSample s{};
      s.t_sample_ns = CoreTimeNs{static_cast<std::int64_t>(seq) * 500'000};
      s.t_rx_ns = CoreTimeNs{static_cast<std::int64_t>(seq) * 500'000 + 1000};
      s.w_i_in_i_radps = Vec3<FrameI>{{static_cast<double>(seq), -static_cast<double>(seq), 1.0}};
      while (imu_q->try_push(s) != ErrorCode::kOk) {
        std::this_thread::yield();
      }
      if (duration_s >= 10) {
        std::this_thread::sleep_until(start_tp + imu_period * static_cast<std::int64_t>(seq));
      }
    }
  });

  std::thread lidar_prod([&]() {
    for (std::uint64_t seq = 1U; seq <= lidar_target; ++seq) {
      LidarInfoPacket p{};
      p.scan_id = seq;
      p.t_end_ns = CoreTimeNs{static_cast<std::int64_t>(seq) * 10'000'000};
      p.n_inliers = static_cast<std::uint32_t>(seq % 5000U);
      p.residual_scale_s = static_cast<double>(seq) * 0.5;
      while (pkt_q->try_push(p) != ErrorCode::kOk) {
        std::this_thread::yield();
      }
      if (duration_s >= 10) {
        std::this_thread::sleep_until(start_tp + lidar_period * static_cast<std::int64_t>(seq));
      }
    }
  });

  std::thread health_writer([&]() {
    std::uint32_t seq = 1U;
    while (!done.load(std::memory_order_acquire)) {
      HealthSnapshot h{};
      h.t_pub_ns = CoreTimeNs{static_cast<std::int64_t>(seq)};
      h.health_bits = seq;
      h.log_drop_count = seq;
      h.ptp_offset_ms = static_cast<double>(seq);
      health_lock.write(h);
      ++seq;
      if ((seq & 0x3FU) == 0U) {
        std::this_thread::yield();
      }
    }
  });

  std::vector<std::thread> readers;
  for (int r = 0; r < 4; ++r) {
    readers.emplace_back([&]() {
      std::int64_t prev = 0;
      while (!done.load(std::memory_order_acquire)) {
        HealthSnapshot h{};
        if (health_lock.try_read(h) && h.t_pub_ns.ns() > 0) {
          const auto v = static_cast<std::uint32_t>(h.t_pub_ns.ns());
          if (
            h.health_bits != v || h.log_drop_count != v ||
            h.ptp_offset_ms != static_cast<double>(v) || h.t_pub_ns.ns() < prev) {
            torn_reads.fetch_add(1U, std::memory_order_relaxed);
          }
          prev = h.t_pub_ns.ns();
          valid_reads.fetch_add(1U, std::memory_order_relaxed);
        }
      }
    });
  }

  std::uint64_t imu_rx = 0U;
  std::uint64_t lidar_rx = 0U;
  while (imu_rx < imu_target || lidar_rx < lidar_target) {
    ImuSample s{};
    if (imu_q->try_pop(s) == ErrorCode::kOk) {
      ++imu_rx;
      ASSERT_EQ(s.t_sample_ns.ns(), static_cast<std::int64_t>(imu_rx) * 500'000);
      ASSERT_DOUBLE_EQ(s.w_i_in_i_radps.x(), static_cast<double>(imu_rx));
    }
    LidarInfoPacket p{};
    if (pkt_q->try_pop(p) == ErrorCode::kOk) {
      ++lidar_rx;
      ASSERT_EQ(p.scan_id, lidar_rx);
      ASSERT_DOUBLE_EQ(p.residual_scale_s, static_cast<double>(lidar_rx) * 0.5);
    }
  }

  done.store(true, std::memory_order_release);
  imu_prod.join();
  lidar_prod.join();
  health_writer.join();
  for (auto & rd : readers) {
    rd.join();
  }
  const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - start_tp)
                            .count();
  if (duration_s >= 10) {
    std::printf(
      "[STRESS] duration_s=%d elapsed_ms=%lld imu_rx=%llu lidar_rx=%llu "
      "seqlock_valid_reads=%llu torn_reads=%llu\n",
      duration_s, static_cast<long long>(elapsed_ms), static_cast<unsigned long long>(imu_rx),
      static_cast<unsigned long long>(lidar_rx),
      static_cast<unsigned long long>(valid_reads.load()),
      static_cast<unsigned long long>(torn_reads.load()));
  }

  EXPECT_EQ(imu_rx, imu_target);
  EXPECT_EQ(lidar_rx, lidar_target);
  EXPECT_EQ(torn_reads.load(), 0U);
  EXPECT_GT(valid_reads.load(), 0U);
}

}  // namespace
