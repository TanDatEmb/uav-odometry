// Tests for OctVoxMap (L5, M1, D-b, F10, ASM-03): 20 km precision + float32 must-fail, HKNN, LRU.
#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "odom_core/map/oct_vox_map.hpp"
#include "odom_core/types/params_generated.hpp"

namespace
{

using uav_odom::map::KnnResult;
using uav_odom::map::MapStats;
using uav_odom::map::OctVoxConfig;
using uav_odom::map::OctVoxMap;
using uav_odom::types::ErrorCode;
using uav_odom::types::FrameO;
using uav_odom::types::Vec3;

constexpr double kOneMmM = 1.0e-3;
constexpr double kTwentyKmM = 20000.0;

[[nodiscard]] bool passes_1mm_budget(double max_err_m) noexcept
{
  return std::isfinite(max_err_m) && max_err_m <= kOneMmM;
}

[[nodiscard]] double dist3(const Vec3<FrameO> & a, const Vec3<FrameO> & b) noexcept
{
  const double dx = a.x() - b.x();
  const double dy = a.y() - b.y();
  const double dz = a.z() - b.z();
  return std::sqrt((dx * dx) + (dy * dy) + (dz * dz));
}

[[nodiscard]] Vec3<FrameO> roundtrip_global_float32(const Vec3<FrameO> & p) noexcept
{
  const auto fx = static_cast<float>(p.x());
  const auto fy = static_cast<float>(p.y());
  const auto fz = static_cast<float>(p.z());
  return Vec3<FrameO>{{static_cast<double>(fx), static_cast<double>(fy), static_cast<double>(fz)}};
}

class SplitMix64
{
public:
  explicit SplitMix64(std::uint64_t seed) noexcept : state_(seed) {}

  std::uint64_t next_u64() noexcept
  {
    state_ += 0x9e3779b97f4a7c15ULL;
    std::uint64_t z = state_;
    z = (z ^ (z >> 30U)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27U)) * 0x94d049bb133111ebULL;
    return z ^ (z >> 31U);
  }

  double uniform(double lo, double hi) noexcept
  {
    constexpr double kInv53 = 1.0 / static_cast<double>(1ULL << 53U);
    const double u = static_cast<double>(next_u64() >> 11U) * kInv53;
    return lo + ((hi - lo) * u);
  }

private:
  std::uint64_t state_;
};

TEST(M1OctVoxMap, RejectsInvalidCfgAndNonFinite)
{
  OctVoxMap map;
  EXPECT_FALSE(map.is_initialized());
  const Vec3<FrameO> zero{{0.0, 0.0, 0.0}};
  EXPECT_EQ(map.add_point(zero, zero), ErrorCode::kEmpty);
  EXPECT_EQ(map.query_knn(zero, 1U, 0.5).error(), ErrorCode::kEmpty);

  OctVoxConfig bad{};
  bad.voxel_size_m = uav_odom::params::kSVox.min_val - 0.05;
  bad.pool_capacity = 16U;
  EXPECT_EQ(map.init(bad), ErrorCode::kOutOfRange);

  bad.voxel_size_m = uav_odom::params::kSVox.max_val + 0.05;
  EXPECT_EQ(map.init(bad), ErrorCode::kOutOfRange);

  bad.voxel_size_m = uav_odom::params::kSVox.max_val;
  bad.pool_capacity = 0U;
  EXPECT_EQ(map.init(bad), ErrorCode::kOutOfRange);

  bad.pool_capacity = 16U;
  bad.max_subvoxel_pts = 0U;
  EXPECT_EQ(map.init(bad), ErrorCode::kOutOfRange);

  bad.max_subvoxel_pts = 1U;
  bad.voxel_size_m = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(map.init(bad), ErrorCode::kNotFinite);

  bad.voxel_size_m = uav_odom::params::kSVox.max_val;
  ASSERT_EQ(map.init(bad), ErrorCode::kOk);
  EXPECT_TRUE(map.is_initialized());

  const Vec3<FrameO> nan_pt{{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}};
  EXPECT_EQ(map.add_point(nan_pt, zero), ErrorCode::kNotFinite);
  EXPECT_EQ(map.add_point(zero, nan_pt), ErrorCode::kNotFinite);
  EXPECT_EQ(map.query_knn(nan_pt, 1U, 0.5).error(), ErrorCode::kNotFinite);
  EXPECT_EQ(map.query_knn(zero, 0U, 0.5).error(), ErrorCode::kOutOfRange);
  EXPECT_EQ(map.query_knn(zero, uav_odom::map::kMaxKnn + 1U, 0.5).error(), ErrorCode::kOutOfRange);
  EXPECT_EQ(map.query_knn(zero, 1U, 0.0).error(), ErrorCode::kOutOfRange);
}

TEST(M1OctVoxMap, BlockLocal20KmSubMillimeter)
{
  const std::array<double, 2> voxel_sizes{
    uav_odom::params::kSVox.min_val, uav_odom::params::kSVox.max_val};
  const std::array<Vec3<FrameO>, 2> anchors{{
    Vec3<FrameO>{{kTwentyKmM, kTwentyKmM, 500.0}},
    Vec3<FrameO>{{-kTwentyKmM, kTwentyKmM, -100.0}},
  }};

  SplitMix64 rng{0x20261207ULL};
  for (double s_vox : voxel_sizes) {
    for (const auto & anchor : anchors) {
      OctVoxMap far_map;
      OctVoxMap origin_map;
      OctVoxConfig cfg{};
      cfg.voxel_size_m = s_vox;
      cfg.pool_capacity = 512U;
      cfg.max_subvoxel_pts = 1U;
      ASSERT_EQ(far_map.init(cfg), ErrorCode::kOk);
      ASSERT_EQ(origin_map.init(cfg), ErrorCode::kOk);

      double max_recon_err_m = 0.0;
      for (int i = 0; i < 200; ++i) {
        // Place well-separated single points across voxels so each stays singleton in its subvoxel.
        const Vec3<FrameO> rel{{
          (static_cast<double>(i % 20) * 1.1) + rng.uniform(0.01, 0.08),
          (static_cast<double>((i / 20) % 10) * 1.1) + rng.uniform(0.01, 0.08),
          rng.uniform(-0.8, 0.8),
        }};
        const Vec3<FrameO> far_pt = anchor + rel;
        ASSERT_EQ(far_map.add_point(far_pt, anchor), ErrorCode::kOk);
        ASSERT_EQ(origin_map.add_point(rel, Vec3<FrameO>{}), ErrorCode::kOk);

        const auto far_res = far_map.query_knn(far_pt, 1U, 0.05);
        ASSERT_TRUE(far_res.is_ok());
        ASSERT_EQ(far_res.value().count, 1U);
        max_recon_err_m =
          std::max(max_recon_err_m, dist3(far_res.value().items[0].point_o, far_pt));

        // Verify query distance invariance between origin and 20 km.
        const Vec3<FrameO> d_query{{0.013, -0.021, 0.007}};
        const auto q_far = far_map.query_knn(far_pt + d_query, 1U, 0.1);
        const auto q_org = origin_map.query_knn(rel + d_query, 1U, 0.1);
        ASSERT_TRUE(q_far.is_ok());
        ASSERT_TRUE(q_org.is_ok());
        ASSERT_EQ(q_far.value().count, 1U);
        ASSERT_EQ(q_org.value().count, 1U);
        const double d_diff = std::abs(
          std::sqrt(q_far.value().items[0].dist_sq_m2) -
          std::sqrt(q_org.value().items[0].dist_sq_m2));
        EXPECT_LT(d_diff, 1.0e-6);
      }

      EXPECT_TRUE(passes_1mm_budget(max_recon_err_m))
        << "s_vox=" << s_vox << " max_recon_err_m=" << max_recon_err_m;
      EXPECT_LT(max_recon_err_m, 1.0e-4);
    }
  }
}

TEST(M1OctVoxMap, MustFailFloat32At20KmGt1Mm)
{
  // Mandatory WP-M0-05 must-fail: storing global float32 coordinates at 20 km drops below 1 mm.
  OctVoxMap block_map;
  OctVoxConfig cfg{};
  cfg.voxel_size_m = uav_odom::params::kSVox.max_val;
  cfg.pool_capacity = 64U;
  cfg.max_subvoxel_pts = 1U;
  ASSERT_EQ(block_map.init(cfg), ErrorCode::kOk);

  const Vec3<FrameO> center{{kTwentyKmM, kTwentyKmM, kTwentyKmM}};
  double float32_max_err_m = 0.0;
  double block_max_err_m = 0.0;

  // Near 20000.0 (2^14 .. 2^15), 1 float32 ULP is 2^-10 = 1/1024 m (~0.97656 mm), half-ULP ~0.488 mm
  // per axis -> up to ~1.69 mm in 3D when crossing ULP midpoints or step offsets.
  for (int i = 0; i < 64; ++i) {
    const double step = static_cast<double>(i) * 1.0 + 0.0009765625;
    const Vec3<FrameO> pt{{center.x() + step, center.y() + step, center.z() + step}};
    const Vec3<FrameO> f32_recon = roundtrip_global_float32(pt);
    float32_max_err_m = std::max(float32_max_err_m, dist3(f32_recon, pt));

    ASSERT_EQ(block_map.add_point(pt, center), ErrorCode::kOk);
    const auto res = block_map.query_knn(pt, 1U, 0.05);
    ASSERT_TRUE(res.is_ok());
    ASSERT_EQ(res.value().count, 1U);
    block_max_err_m = std::max(block_max_err_m, dist3(res.value().items[0].point_o, pt));
  }

  EXPECT_GT(float32_max_err_m, kOneMmM);
  EXPECT_FALSE(passes_1mm_budget(float32_max_err_m));
  EXPECT_TRUE(passes_1mm_budget(block_max_err_m));
  EXPECT_LT(block_max_err_m, 1.0e-5);
}

TEST(L5OctVoxMap, HknnMatchesBruteForceWithinVox)
{
  const double s_vox = uav_odom::params::kSVox.max_val;
  OctVoxMap map;
  OctVoxConfig cfg{};
  cfg.voxel_size_m = s_vox;
  cfg.pool_capacity = 4096U;
  cfg.max_subvoxel_pts = 1U;
  ASSERT_EQ(map.init(cfg), ErrorCode::kOk);

  SplitMix64 rng{0xBEEF1234ULL};
  std::vector<Vec3<FrameO>> stored_pts;
  stored_pts.reserve(400U);
  const Vec3<FrameO> center{{12.0, -7.0, 3.0}};

  for (int i = 0; i < 400; ++i) {
    const Vec3<FrameO> pt{{
      center.x() + rng.uniform(-3.0, 3.0),
      center.y() + rng.uniform(-3.0, 3.0),
      center.z() + rng.uniform(-2.0, 2.0),
    }};
    ASSERT_EQ(map.add_point(pt, center), ErrorCode::kOk);
    // Recover exact quantized stored point via k=1 around pt when subvoxel is unique.
    const auto chk = map.query_knn(pt, 1U, 1.0e-3);
    ASSERT_TRUE(chk.is_ok());
    if (chk.value().count == 1U) {
      bool dup = false;
      for (const auto & ex : stored_pts) {
        if (dist3(ex, chk.value().items[0].point_o) < 1.0e-9) {
          dup = true;
          break;
        }
      }
      if (!dup) {
        stored_pts.push_back(chk.value().items[0].point_o);
      }
    }
  }

  const std::size_t k = 5U;
  const double r_max_m = s_vox;
  for (int q = 0; q < 100; ++q) {
    const Vec3<FrameO> query{{
      center.x() + rng.uniform(-2.8, 2.8),
      center.y() + rng.uniform(-2.8, 2.8),
      center.z() + rng.uniform(-1.8, 1.8),
    }};
    const auto hknn = map.query_knn(query, k, r_max_m);
    ASSERT_TRUE(hknn.is_ok());

    std::vector<double> bf_d2;
    for (const auto & pt : stored_pts) {
      const double dx = pt.x() - query.x();
      const double dy = pt.y() - query.y();
      const double dz = pt.z() - query.z();
      const double d2 = (dx * dx) + (dy * dy) + (dz * dz);
      if (d2 <= r_max_m * r_max_m) {
        bf_d2.push_back(d2);
      }
    }
    std::sort(bf_d2.begin(), bf_d2.end());
    if (bf_d2.size() > k) {
      bf_d2.resize(k);
    }

    ASSERT_EQ(hknn.value().count, bf_d2.size()) << "query #" << q;
    for (std::size_t i = 0U; i < bf_d2.size(); ++i) {
      EXPECT_NEAR(hknn.value().items[i].dist_sq_m2, bf_d2[i], 1.0e-10) << "query #" << q;
    }
  }
}

TEST(L5OctVoxMap, SpatialLruEvictsAndPrunes)
{
  // 1. Small pool capacity forces spatial-LRU eviction: far voxels must be evicted before near ones.
  OctVoxMap map;
  OctVoxConfig cfg{};
  cfg.voxel_size_m = uav_odom::params::kSVox.max_val;
  cfg.pool_capacity = 32U;
  cfg.max_subvoxel_pts = 1U;
  cfg.window_half_xy_m = 120.0;
  cfg.window_half_z_m = 40.0;
  ASSERT_EQ(map.init(cfg), ErrorCode::kOk);

  const std::size_t initial_pool_bytes = map.stats().pool_bytes;
  const Vec3<FrameO> origin{{0.0, 0.0, 0.0}};

  // Insert 16 far voxels (oldest, ~80 m away) and 16 near voxels (newest, ~2 m away).
  for (int i = 0; i < 16; ++i) {
    ASSERT_EQ(
      map.add_point(Vec3<FrameO>{{80.0 + static_cast<double>(i) * 1.1, 0.0, 0.0}}, origin),
      ErrorCode::kOk);
  }
  const Vec3<FrameO> kept_near{{1.2, 0.2, 0.1}};
  ASSERT_EQ(map.add_point(kept_near, origin), ErrorCode::kOk);
  for (int i = 1; i < 16; ++i) {
    ASSERT_EQ(
      map.add_point(Vec3<FrameO>{{2.0 + static_cast<double>(i) * 1.1, 0.0, 0.0}}, origin),
      ErrorCode::kOk);
  }
  EXPECT_EQ(map.stats().active_voxels, 32U);

  // Trigger eviction: oldest+farthest (80..96.5 m) must be evicted; kept_near must survive.
  for (int i = 0; i < 8; ++i) {
    ASSERT_EQ(
      map.add_point(Vec3<FrameO>{{1.2, 1.0 + static_cast<double>(i) * 1.1, 0.0}}, origin),
      ErrorCode::kOk);
  }
  EXPECT_EQ(map.stats().active_voxels, 32U);
  EXPECT_EQ(map.stats().eviction_count, 8U);
  EXPECT_EQ(map.stats().pool_bytes, initial_pool_bytes);

  const auto near_chk = map.query_knn(kept_near, 1U, 0.05);
  ASSERT_TRUE(near_chk.is_ok());
  EXPECT_EQ(near_chk.value().count, 1U);

  // 2. Window pruning keeps 240 x 240 m active area around UAV, no TTL (repeated queries retain).
  const auto kept_chk = map.query_knn(kept_near, 1U, 0.05);
  ASSERT_TRUE(kept_chk.is_ok());
  EXPECT_EQ(kept_chk.value().count, 1U);

  // Move center to (200, 0, 0): all remaining voxels around 1..96 m fall > 120 m except > 80 m.
  const std::uint32_t pruned = map.prune_outside(Vec3<FrameO>{{200.0, 0.0, 0.0}});
  EXPECT_GT(pruned, 0U);
  EXPECT_EQ(map.stats().pool_bytes, initial_pool_bytes);

  // 3. Long sliding trajectory (2400 steps = 2.4 km): RAM pool_bytes stays strictly flat.
  for (int step = 0; step < 2400; ++step) {
    const Vec3<FrameO> pos{{200.0 + static_cast<double>(step), 0.0, 0.0}};
    ASSERT_EQ(map.add_point(pos + Vec3<FrameO>{{2.0, 1.0, 0.0}}, pos), ErrorCode::kOk);
    if (step % 20 == 0) {
      (void)map.prune_outside(pos);
    }
    EXPECT_EQ(map.stats().pool_bytes, initial_pool_bytes);
  }
}

TEST(F10OctVoxMap, ReportsPoolAndSnapshotBytes)
{
  OctVoxMap map;
  OctVoxConfig cfg{};
  cfg.voxel_size_m = uav_odom::params::kSVox.max_val;
  cfg.pool_capacity = 1000U;
  cfg.max_subvoxel_pts = 20U;
  ASSERT_EQ(map.init(cfg), ErrorCode::kOk);

  const MapStats empty_stats = map.stats();
  EXPECT_EQ(empty_stats.active_voxels, 0U);
  EXPECT_EQ(empty_stats.active_points, 0U);
  EXPECT_EQ(empty_stats.snapshot_bytes, 0U);
  EXPECT_GT(empty_stats.pool_bytes, 0U);
  EXPECT_EQ(empty_stats.bucket_count, 2048U);

  const Vec3<FrameO> c{{0.0, 0.0, 0.0}};
  ASSERT_EQ(map.add_point(Vec3<FrameO>{{0.1, 0.1, 0.1}}, c), ErrorCode::kOk);
  ASSERT_EQ(map.add_point(Vec3<FrameO>{{0.12, 0.12, 0.12}}, c), ErrorCode::kOk);
  ASSERT_EQ(map.add_point(Vec3<FrameO>{{0.35, 0.1, 0.1}}, c), ErrorCode::kOk);

  const MapStats st = map.stats();
  EXPECT_EQ(st.active_voxels, 1U);
  EXPECT_EQ(st.active_points, 2U);
  EXPECT_EQ(st.snapshot_bytes, 13U + (2U * 13U));
  EXPECT_EQ(st.pool_bytes, empty_stats.pool_bytes);

  map.clear();
  const MapStats cleared = map.stats();
  EXPECT_EQ(cleared.active_voxels, 0U);
  EXPECT_EQ(cleared.active_points, 0U);
  EXPECT_EQ(cleared.snapshot_bytes, 0U);
  EXPECT_EQ(cleared.pool_bytes, empty_stats.pool_bytes);
}

TEST(L5OctVoxMap, RejectsRadiusExceedingVoxelSize)
{
  OctVoxMap map;
  OctVoxConfig cfg{uav_odom::params::kSVox.max_val, 16U, 1U, 0.0, 0.0};
  ASSERT_EQ(map.init(cfg), ErrorCode::kOk);
  const Vec3<FrameO> q{{0.49, 0.1, 0.1}};
  ASSERT_EQ(map.add_point(Vec3<FrameO>{{1.01, 0.1, 0.1}}, q), ErrorCode::kOk);
  EXPECT_EQ(map.query_knn(q, 1U, cfg.voxel_size_m + 0.1).error(), ErrorCode::kOutOfRange);
  const auto ok_res = map.query_knn(q, 1U, cfg.voxel_size_m);
  ASSERT_TRUE(ok_res.is_ok());
  EXPECT_EQ(ok_res.value().count, 0U);
}

}  // namespace
