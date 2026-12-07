// Static-pool OctVox/HKNN local map with block-local double/float coords (L5, M1, D-b, F10).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "odom_core/types/frames.hpp"
#include "odom_core/types/result.hpp"

namespace uav_odom::map
{

inline constexpr std::size_t kSubvoxCount = 8U;
inline constexpr std::size_t kMaxKnn = 8U;
inline constexpr std::uint32_t kInvalidSlot = std::numeric_limits<std::uint32_t>::max();
inline constexpr std::uint8_t kDefaultMaxSubPts = 20U;

struct VoxelKey
{
  std::int32_t ix{0}, iy{0}, iz{0};
  [[nodiscard]] constexpr bool operator==(const VoxelKey & o) const noexcept
  {
    return ix == o.ix && iy == o.iy && iz == o.iz;
  }
};

struct OctVoxConfig
{
  double voxel_size_m{0.0};
  std::uint32_t pool_capacity{0U};
  std::uint8_t max_subvoxel_pts{kDefaultMaxSubPts};
  double window_half_xy_m{0.0};
  double window_half_z_m{0.0};
};

struct OctVoxCell
{
  VoxelKey key{};
  std::array<std::array<float, types::kVec3Dim>, kSubvoxCount> pts{};
  std::array<std::uint8_t, kSubvoxCount> counts{};
  std::uint32_t lru_prev{kInvalidSlot}, lru_next{kInvalidSlot}, hash_next{kInvalidSlot};
  std::uint8_t occupied{0U};
};

struct KnnNeighbor
{
  types::Vec3<types::FrameO> point_o{};
  double dist_sq_m2{0.0};
};
struct KnnResult
{
  std::array<KnnNeighbor, kMaxKnn> items{};
  std::size_t count{0U};
};
struct MapStats
{
  std::uint32_t active_voxels{0U}, active_points{0U}, pool_capacity{0U}, bucket_count{0U};
  std::uint64_t eviction_count{0U};
  std::size_t cell_bytes{sizeof(OctVoxCell)}, pool_bytes{0U}, snapshot_bytes{0U};
};

class OctVoxMap
{
public:
  [[nodiscard]] types::ErrorCode init(const OctVoxConfig & cfg) noexcept;
  void clear() noexcept;
  [[nodiscard]] types::ErrorCode add_point(
    const types::Vec3<types::FrameO> & pt_o, const types::Vec3<types::FrameO> & ref_o) noexcept;
  [[nodiscard]] types::Result<KnnResult> query_knn(
    const types::Vec3<types::FrameO> & query_o, std::size_t k, double max_dist_m) const noexcept;
  std::uint32_t prune_outside(const types::Vec3<types::FrameO> & center_o) noexcept;
  [[nodiscard]] MapStats stats() const noexcept;
  [[nodiscard]] bool is_initialized() const noexcept { return initialized_; }

private:
  struct KnnCtx;
  void lru_unlink(std::uint32_t slot) noexcept;
  void lru_push_front(std::uint32_t slot) noexcept;
  [[nodiscard]] std::uint32_t find_slot(const VoxelKey & key) const noexcept;
  [[nodiscard]] std::uint32_t acquire_slot(
    const VoxelKey & key, const types::Vec3<types::FrameO> & ref_o) noexcept;
  [[nodiscard]] std::uint32_t select_evict_slot(
    const types::Vec3<types::FrameO> & ref_o) const noexcept;
  void evict_slot(std::uint32_t slot) noexcept;
  void probe_voxel(const VoxelKey & d_off, KnnCtx & ctx) const noexcept;

  bool initialized_{false};
  OctVoxConfig cfg_{};
  double inv_voxel_size_{0.0}, half_voxel_size_{0.0};
  std::uint32_t bucket_mask_{0U}, free_head_{kInvalidSlot};
  std::uint32_t lru_head_{kInvalidSlot}, lru_tail_{kInvalidSlot};
  std::uint32_t active_voxels_{0U}, active_points_{0U};
  std::uint64_t eviction_count_{0U};
  std::vector<OctVoxCell> cells_{};
  std::vector<std::uint32_t> buckets_{};
};

}  // namespace uav_odom::map
