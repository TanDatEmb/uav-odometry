// Alloc-trap test (rule 10 / WP-M0-03): proves hot-path primitives perform zero heap
// allocations and proves the trap catches an intentional `new` (must-fail).
#include <gtest/gtest.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <new>

#include "odom_core/health/perf_counter.hpp"
#include "odom_core/log/flight_recorder.hpp"
#include "odom_core/map/oct_vox_map.hpp"
#include "odom_core/types/frames.hpp"
#include "odom_core/types/icd_structs.hpp"
#include "odom_core/types/params_generated.hpp"
#include "odom_core/types/result.hpp"
#include "odom_core/types/seqlock.hpp"
#include "odom_core/types/spsc_queue.hpp"
#include "odom_core/types/timestamps.hpp"

namespace
{

thread_local bool g_trap_armed = false;
thread_local std::size_t g_alloc_count = 0U;
std::atomic<std::uintptr_t> g_escape_sink{0U};

void * tracked_alloc(std::size_t sz) noexcept
{
  if (g_trap_armed) {
    ++g_alloc_count;
  }
  return std::malloc(sz == 0U ? 1U : sz);
}

void * tracked_aligned_alloc(std::size_t sz, std::align_val_t al) noexcept
{
  if (g_trap_armed) {
    ++g_alloc_count;
  }
  const std::size_t align = static_cast<std::size_t>(al);
  const std::size_t eff_align = align < sizeof(void *) ? sizeof(void *) : align;
  void * ptr = nullptr;
  if (posix_memalign(&ptr, eff_align, sz == 0U ? 1U : sz) != 0) {
    return nullptr;
  }
  return ptr;
}

struct AllocTrapScope
{
  AllocTrapScope() noexcept
  {
    g_alloc_count = 0U;
    g_trap_armed = true;
  }
  ~AllocTrapScope() noexcept { g_trap_armed = false; }
  [[nodiscard]] std::size_t allocations() const noexcept { return g_alloc_count; }
};

__attribute__((noinline)) int * allocate_for_must_fail()
{
  int * ptr = new int(42);
  g_escape_sink.store(reinterpret_cast<std::uintptr_t>(ptr), std::memory_order_relaxed);
  return ptr;
}

}  // namespace

void * operator new(std::size_t sz)
{
  void * ptr = tracked_alloc(sz);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}
void * operator new[](std::size_t sz) { return ::operator new(sz); }
void * operator new(std::size_t sz, const std::nothrow_t &) noexcept { return tracked_alloc(sz); }
void * operator new[](std::size_t sz, const std::nothrow_t &) noexcept { return tracked_alloc(sz); }
void * operator new(std::size_t sz, std::align_val_t al)
{
  void * ptr = tracked_aligned_alloc(sz, al);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}
void * operator new[](std::size_t sz, std::align_val_t al) { return ::operator new(sz, al); }
void * operator new(std::size_t sz, std::align_val_t al, const std::nothrow_t &) noexcept
{
  return tracked_aligned_alloc(sz, al);
}
void * operator new[](std::size_t sz, std::align_val_t al, const std::nothrow_t &) noexcept
{
  return tracked_aligned_alloc(sz, al);
}
void operator delete(void * ptr) noexcept { std::free(ptr); }
void operator delete[](void * ptr) noexcept { std::free(ptr); }
void operator delete(void * ptr, std::size_t) noexcept { std::free(ptr); }
void operator delete[](void * ptr, std::size_t) noexcept { std::free(ptr); }
void operator delete(void * ptr, const std::nothrow_t &) noexcept { std::free(ptr); }
void operator delete[](void * ptr, const std::nothrow_t &) noexcept { std::free(ptr); }
void operator delete(void * ptr, std::align_val_t) noexcept { std::free(ptr); }
void operator delete[](void * ptr, std::align_val_t) noexcept { std::free(ptr); }
void operator delete(void * ptr, std::size_t, std::align_val_t) noexcept { std::free(ptr); }
void operator delete[](void * ptr, std::size_t, std::align_val_t) noexcept { std::free(ptr); }

namespace
{

using namespace uav_odom::types;
using uav_odom::health::PerfCounter;

TEST(AllocTrap, HotPathZeroAllocations)
{
  SpscQueue<ImuSample, 16U> q;
  SeqLock<HealthSnapshot> lock;
  PerfCounter perf{DurationNs{5'000'000}};
  Transform<FrameO, FrameI> tf{};
  Vec3<FrameI> v{{1.0, 2.0, 3.0}};

  const AllocTrapScope trap;
  for (int i = 0; i < 64; ++i) {
    ImuSample s{};
    s.t_sample_ns = CoreTimeNs{i + 1};
    ASSERT_EQ(q.try_push(s), ErrorCode::kOk);
    ImuSample out{};
    ASSERT_EQ(q.try_pop(out), ErrorCode::kOk);

    HealthSnapshot h{};
    h.t_pub_ns = out.t_sample_ns;
    lock.write(h);
    HealthSnapshot h_out{};
    ASSERT_TRUE(lock.try_read(h_out));

    perf.record(DurationNs{100'000});
    ASSERT_GT(perf.snapshot().count, 0U);

    const auto p_o = tf * v;
    ASSERT_TRUE(Result<double>::ok(p_o.x()).is_ok());
  }
  EXPECT_EQ(trap.allocations(), 0U);
}

TEST(AllocTrap, MustFailDetectsHeapAllocation)
{
  const AllocTrapScope trap;
  int * ptr = allocate_for_must_fail();
  const std::size_t caught = trap.allocations();
  delete ptr;
  EXPECT_GT(caught, 0U);
}

TEST(AllocTrap, OctVoxMapHotPathZeroAllocations)
{
  uav_odom::map::OctVoxMap map;
  uav_odom::map::OctVoxConfig cfg{};
  cfg.voxel_size_m = uav_odom::params::kSVox.max_val;
  cfg.pool_capacity = 512U;
  cfg.max_subvoxel_pts = 20U;
  cfg.window_half_xy_m = 120.0;
  cfg.window_half_z_m = 40.0;
  ASSERT_EQ(map.init(cfg), ErrorCode::kOk);

  const AllocTrapScope trap;
  const Vec3<FrameO> origin{{0.0, 0.0, 0.0}};
  for (int i = 0; i < 2000; ++i) {
    const Vec3<FrameO> pt{{
      static_cast<double>(i % 40) * 1.1,
      static_cast<double>(i / 40) * 1.1,
      0.2,
    }};
    ASSERT_EQ(map.add_point(pt, origin), ErrorCode::kOk);
    if ((i % 10) == 0) {
      const auto knn = map.query_knn(pt, 5U, uav_odom::params::kSVox.max_val);
      ASSERT_TRUE(knn.is_ok());
      EXPECT_GE(knn.value().count, 1U);
    }
    if ((i % 200) == 199) {
      (void)map.prune_outside(pt);
    }
  }
  map.clear();
  EXPECT_EQ(trap.allocations(), 0U);
}

TEST(AllocTrap, FlightRecorderHotZeroAllocs)
{
  const auto dir = std::filesystem::temp_directory_path() / "wp07_alloc_trap";
  std::filesystem::remove_all(dir);
  uav_odom::log::FlightRecorder rec;
  uav_odom::log::RecorderConfig cfg{};
  cfg.output_dir = dir.string();
  cfg.boot_header.git_commit = "abc";
  cfg.boot_header.build_flags = "-O2";
  cfg.boot_header.cpu_arch = "x86_64";
  cfg.boot_header.airframe_id = "quad";
  cfg.boot_header.lidar_serial = "MID360S_1";
  cfg.boot_header.c_body_l_m = {0.0, 0.0, -0.05};
  cfg.boot_header.r_body_m = 0.45;
  cfg.boot_header.extrinsics_sha256 = "bb";
  cfg.boot_header.m15_config_sha256 = "cc";
  cfg.boot_header.px4_config_sha256 = "dd";
  cfg.boot_header.origin_gamma_mps2 = 9.81;
  ASSERT_EQ(rec.start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 32> payload{};
  static uav_odom::log::T1Checkpoint cp{};
  cp.oosm_bytes = 64U;
  cp.pending_ack_count = 1U;
  const AllocTrapScope trap;
  for (int idx = 0; idx < 64; ++idx) {
    const CoreTimeNs t_ns{static_cast<std::int64_t>(idx + 1) * 10'000'000LL};
    EXPECT_EQ(
      rec.try_push_record(
        uav_odom::log::ProducerLane::kT1, uav_odom::log::LogChannel::kT1, t_ns, payload.data(),
        payload.size()),
      ErrorCode::kOk);
    EXPECT_EQ(
      rec.try_push_record(
        uav_odom::log::ProducerLane::kT2, uav_odom::log::LogChannel::kTier2Imu, t_ns,
        payload.data(), payload.size()),
      ErrorCode::kOk);
    if ((idx % 16) == 0) {
      cp.t_ns = t_ns;
      EXPECT_EQ(rec.try_push_checkpoint(cp), ErrorCode::kOk);
    }
    if (idx == 32) {
      rec.request_incident(2U, t_ns);
    }
    (void)rec.drop_count();
    (void)rec.io_error_count();
  }
  EXPECT_EQ(trap.allocations(), 0U);
  EXPECT_TRUE(rec.stop());
  std::filesystem::remove_all(dir);
}

}  // namespace
