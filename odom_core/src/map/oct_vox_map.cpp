// Pure C++17 static-pool OctVox/HKNN local map (L5, M1, D-b, F10). No ROS or hot-path alloc.
#include "odom_core/map/oct_vox_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "odom_core/types/params_generated.hpp"

namespace uav_odom::map
{
namespace
{

constexpr std::uint32_t kEvictProbeCount = 16U;
constexpr std::uint32_t kHashPrimeX = 73856093U;
constexpr std::uint32_t kHashPrimeY = 19349663U;
constexpr std::uint32_t kHashPrimeZ = 83492791U;
constexpr std::uint32_t kMaxBuckets = 1U << 24U;
constexpr std::int32_t kMaxCoordAbs = 100000000;
constexpr double kHalf = 0.5;
constexpr std::size_t kSnapHdrBytes = 1U;
constexpr std::int32_t kNbrGridSize = 27;

[[nodiscard]] bool is_finite_vec(const types::Vec3<types::FrameO> & v) noexcept
{
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

[[nodiscard]] double sq(double val) noexcept { return val * val; }

// RT_HOT_BEGIN
[[nodiscard]] std::uint32_t hash_key(const VoxelKey & k, std::uint32_t mask) noexcept
{
  return ((static_cast<std::uint32_t>(k.ix) * kHashPrimeX) ^
          (static_cast<std::uint32_t>(k.iy) * kHashPrimeY) ^
          (static_cast<std::uint32_t>(k.iz) * kHashPrimeZ)) &
         mask;
}

[[nodiscard]] bool point_to_voxel(
  const types::Vec3<types::FrameO> & pt_o, double s_vox, double inv_s, VoxelKey & key,
  std::array<double, types::kVec3Dim> & loc) noexcept
{
  std::array<std::int32_t, types::kVec3Dim> idx{};
  for (std::size_t ax = 0U; ax < types::kVec3Dim; ++ax) {
    const double scaled = pt_o.data[ax] * inv_s;
    if (!std::isfinite(scaled) || std::abs(scaled) >= static_cast<double>(kMaxCoordAbs)) {
      return false;
    }
    double fl = std::floor(scaled);
    double off = pt_o.data[ax] - (fl * s_vox);
    if (off < 0.0 || off >= s_vox) {
      fl += (off < 0.0) ? -1.0 : 1.0;
      off = pt_o.data[ax] - (fl * s_vox);
    }
    idx[ax] = static_cast<std::int32_t>(fl);
    loc[ax] = (off < 0.0) ? 0.0 : off;
  }
  key = VoxelKey{idx[0], idx[1], idx[2]};
  return true;
}
// RT_HOT_END

}  // namespace

struct OctVoxMap::KnnCtx
{
  VoxelKey q_key{};
  std::array<double, types::kVec3Dim> q_loc{};
  double s_vox{0.0}, limit_d2{0.0};
  std::size_t k_max{0U};
  KnnResult res{};

  // RT_HOT_BEGIN
  void push(
    const VoxelKey & key, const std::array<float, types::kVec3Dim> & loc_f, double d2) noexcept
  {
    if (res.count == k_max && d2 >= res.items[res.count - 1U].dist_sq_m2) {
      return;
    }
    const types::Vec3<types::FrameO> pt_o{{
      (static_cast<double>(key.ix) * s_vox) + static_cast<double>(loc_f[0]),
      (static_cast<double>(key.iy) * s_vox) + static_cast<double>(loc_f[1]),
      (static_cast<double>(key.iz) * s_vox) + static_cast<double>(loc_f[2]),
    }};
    std::size_t idx = (res.count < k_max) ? res.count++ : (k_max - 1U);
    while (idx > 0U && res.items[idx - 1U].dist_sq_m2 > d2) {
      res.items[idx] = res.items[idx - 1U];
      --idx;
    }
    res.items[idx] = KnnNeighbor{pt_o, d2};
  }
  // RT_HOT_END
};

types::ErrorCode OctVoxMap::init(const OctVoxConfig & cfg) noexcept
{
  const bool finite_ok = std::isfinite(cfg.voxel_size_m) && std::isfinite(cfg.window_half_xy_m) &&
                         std::isfinite(cfg.window_half_z_m);
  if (!finite_ok) {
    return types::ErrorCode::kNotFinite;
  }
  if (
    cfg.voxel_size_m < params::kSVox.min_val || cfg.voxel_size_m > params::kSVox.max_val ||
    cfg.pool_capacity == 0U || cfg.pool_capacity > kMaxBuckets || cfg.max_subvoxel_pts == 0U ||
    cfg.window_half_xy_m < 0.0 || cfg.window_half_z_m < 0.0) {
    return types::ErrorCode::kOutOfRange;
  }
  cfg_ = cfg;
  inv_voxel_size_ = 1.0 / cfg_.voxel_size_m;
  half_voxel_size_ = cfg_.voxel_size_m * kHalf;
  std::uint32_t buckets = 1U;
  while (buckets < kMaxBuckets && buckets < cfg_.pool_capacity * 2U) {
    buckets <<= 1U;
  }
  bucket_mask_ = buckets - 1U;
  cells_.assign(cfg_.pool_capacity, OctVoxCell{});
  buckets_.assign(buckets, kInvalidSlot);
  initialized_ = true;
  clear();
  return types::ErrorCode::kOk;
}

// RT_HOT_BEGIN
void OctVoxMap::clear() noexcept
{
  if (!initialized_) {
    return;
  }
  std::fill(buckets_.begin(), buckets_.end(), kInvalidSlot);
  for (std::uint32_t i = 0U; i < cfg_.pool_capacity; ++i) {
    cells_[i].counts.fill(0U);
    cells_[i].occupied = 0U;
    cells_[i].lru_next = ((i + 1U) < cfg_.pool_capacity) ? (i + 1U) : kInvalidSlot;
  }
  free_head_ = 0U;
  lru_head_ = lru_tail_ = kInvalidSlot;
  active_voxels_ = active_points_ = 0U;
  eviction_count_ = 0U;
}

void OctVoxMap::lru_unlink(std::uint32_t slot) noexcept
{
  const std::uint32_t prev = cells_[slot].lru_prev, next = cells_[slot].lru_next;
  ((prev != kInvalidSlot) ? cells_[prev].lru_next : lru_head_) = next;
  ((next != kInvalidSlot) ? cells_[next].lru_prev : lru_tail_) = prev;
}

void OctVoxMap::lru_push_front(std::uint32_t slot) noexcept
{
  cells_[slot].lru_prev = kInvalidSlot;
  cells_[slot].lru_next = lru_head_;
  ((lru_head_ != kInvalidSlot) ? cells_[lru_head_].lru_prev : lru_tail_) = slot;
  lru_head_ = slot;
}

std::uint32_t OctVoxMap::find_slot(const VoxelKey & key) const noexcept
{
  std::uint32_t cur = buckets_[hash_key(key, bucket_mask_)];
  while (cur != kInvalidSlot && !(cells_[cur].key == key)) {
    cur = cells_[cur].hash_next;
  }
  return cur;
}

std::uint32_t OctVoxMap::select_evict_slot(const types::Vec3<types::FrameO> & ref_o) const noexcept
{
  std::uint32_t best = kInvalidSlot, cur = lru_tail_;
  double best_d2 = -1.0;
  for (std::uint32_t step = 0U; step < kEvictProbeCount && cur != kInvalidSlot; ++step) {
    const VoxelKey & k = cells_[cur].key;
    const double d2 = sq(((static_cast<double>(k.ix) + kHalf) * cfg_.voxel_size_m) - ref_o.x()) +
                      sq(((static_cast<double>(k.iy) + kHalf) * cfg_.voxel_size_m) - ref_o.y()) +
                      sq(((static_cast<double>(k.iz) + kHalf) * cfg_.voxel_size_m) - ref_o.z());
    if (d2 > best_d2) {
      best_d2 = d2;
      best = cur;
    }
    cur = cells_[cur].lru_prev;
  }
  return best;
}

void OctVoxMap::evict_slot(std::uint32_t slot) noexcept
{
  lru_unlink(slot);
  const std::uint32_t bkt = hash_key(cells_[slot].key, bucket_mask_);
  std::uint32_t cur = buckets_[bkt], prev = kInvalidSlot;
  while (cur != kInvalidSlot && cur != slot) {
    prev = cur;
    cur = cells_[cur].hash_next;
  }
  if (cur == slot) {
    ((prev == kInvalidSlot) ? buckets_[bkt] : cells_[prev].hash_next) = cells_[slot].hash_next;
  }
  for (std::uint8_t & cnt : cells_[slot].counts) {
    active_points_ -= (cnt > 0U) ? 1U : 0U;
    cnt = 0U;
  }
  cells_[slot].occupied = 0U;
  --active_voxels_;
  ++eviction_count_;
  cells_[slot].lru_next = free_head_;
  free_head_ = slot;
}

std::uint32_t OctVoxMap::acquire_slot(
  const VoxelKey & key, const types::Vec3<types::FrameO> & ref_o) noexcept
{
  if (free_head_ == kInvalidSlot) {
    const std::uint32_t victim = select_evict_slot(ref_o);
    if (victim == kInvalidSlot) {
      return kInvalidSlot;
    }
    evict_slot(victim);
  }
  const std::uint32_t slot = free_head_;
  free_head_ = cells_[slot].lru_next;
  cells_[slot].key = key;
  cells_[slot].occupied = 1U;
  const std::uint32_t bkt = hash_key(key, bucket_mask_);
  cells_[slot].hash_next = buckets_[bkt];
  buckets_[bkt] = slot;
  lru_push_front(slot);
  ++active_voxels_;
  return slot;
}

types::ErrorCode OctVoxMap::add_point(
  const types::Vec3<types::FrameO> & pt_o, const types::Vec3<types::FrameO> & ref_o) noexcept
{
  if (!initialized_) {
    return types::ErrorCode::kEmpty;
  }
  if (!is_finite_vec(pt_o) || !is_finite_vec(ref_o)) {
    return types::ErrorCode::kNotFinite;
  }
  VoxelKey key{};
  std::array<double, types::kVec3Dim> loc{};
  if (!point_to_voxel(pt_o, cfg_.voxel_size_m, inv_voxel_size_, key, loc)) {
    return types::ErrorCode::kOutOfRange;
  }
  std::uint32_t slot = find_slot(key);
  if (slot == kInvalidSlot) {
    slot = acquire_slot(key, ref_o);
    if (slot == kInvalidSlot) {
      return types::ErrorCode::kPoolExhausted;
    }
  }
  else {
    lru_unlink(slot);
    lru_push_front(slot);
  }
  const auto sub_idx = static_cast<std::uint8_t>(
    ((loc[0] >= half_voxel_size_) ? 1U : 0U) | ((loc[1] >= half_voxel_size_) ? 2U : 0U) |
    ((loc[2] >= half_voxel_size_) ? 4U : 0U));
  std::uint8_t & cnt = cells_[slot].counts[sub_idx];
  if (cnt < cfg_.max_subvoxel_pts) {
    const float w_old = static_cast<float>(cnt), inv_n = 1.0F / static_cast<float>(cnt + 1U);
    for (std::size_t ax = 0U; ax < types::kVec3Dim; ++ax) {
      float & st = cells_[slot].pts[sub_idx][ax];
      st = (cnt == 0U) ? static_cast<float>(loc[ax])
                       : (((st * w_old) + static_cast<float>(loc[ax])) * inv_n);
    }
    active_points_ += (cnt == 0U) ? 1U : 0U;
    ++cnt;
  }
  return types::ErrorCode::kOk;
}

void OctVoxMap::probe_voxel(const VoxelKey & d_off, KnnCtx & ctx) const noexcept
{
  const double bound = (ctx.res.count < ctx.k_max)
                         ? ctx.limit_d2
                         : std::min(ctx.limit_d2, ctx.res.items[ctx.k_max - 1U].dist_sq_m2);
  const std::array<std::int32_t, types::kVec3Dim> off{d_off.ix, d_off.iy, d_off.iz};
  double box_d2 = 0.0;
  for (std::size_t ax = 0U; ax < types::kVec3Dim; ++ax) {
    const double q = ctx.q_loc[ax];
    const double g = (off[ax] < 0) ? q : ((off[ax] > 0 && q < ctx.s_vox) ? (ctx.s_vox - q) : 0.0);
    box_d2 += sq(g);
  }
  if (box_d2 > bound) {
    return;
  }
  const std::uint32_t slot =
    find_slot(VoxelKey{ctx.q_key.ix + off[0], ctx.q_key.iy + off[1], ctx.q_key.iz + off[2]});
  if (slot == kInvalidSlot) {
    return;
  }
  const OctVoxCell & cell = cells_[slot];
  for (std::size_t sub = 0U; sub < kSubvoxCount; ++sub) {
    if (cell.counts[sub] == 0U) {
      continue;
    }
    double d2 = 0.0;
    for (std::size_t ax = 0U; ax < types::kVec3Dim; ++ax) {
      d2 += sq(((static_cast<double>(off[ax]) * ctx.s_vox) + cell.pts[sub][ax]) - ctx.q_loc[ax]);
    }
    if (d2 <= ctx.limit_d2) {
      ctx.push(cell.key, cell.pts[sub], d2);
    }
  }
}

types::Result<KnnResult> OctVoxMap::query_knn(
  const types::Vec3<types::FrameO> & query_o, std::size_t k, double max_dist_m) const noexcept
{
  if (!initialized_) {
    return types::Result<KnnResult>::err(types::ErrorCode::kEmpty);
  }
  if (!is_finite_vec(query_o) || !std::isfinite(max_dist_m)) {
    return types::Result<KnnResult>::err(types::ErrorCode::kNotFinite);
  }
  if (k == 0U || k > kMaxKnn || max_dist_m <= 0.0 || max_dist_m > cfg_.voxel_size_m) {
    return types::Result<KnnResult>::err(types::ErrorCode::kOutOfRange);
  }
  KnnCtx ctx{};
  ctx.s_vox = cfg_.voxel_size_m;
  ctx.limit_d2 = sq(max_dist_m);
  ctx.k_max = k;
  if (!point_to_voxel(query_o, ctx.s_vox, inv_voxel_size_, ctx.q_key, ctx.q_loc)) {
    return types::Result<KnnResult>::err(types::ErrorCode::kOutOfRange);
  }
  const std::int32_t sx = (ctx.q_loc[0] >= half_voxel_size_) ? 1 : -1;
  const std::int32_t sy = (ctx.q_loc[1] >= half_voxel_size_) ? 1 : -1;
  const std::int32_t sz = (ctx.q_loc[2] >= half_voxel_size_) ? 1 : -1;
  for (std::uint32_t oct = 0U; oct < kSubvoxCount; ++oct) {
    const VoxelKey d_off{
      ((oct & 1U) != 0U) ? sx : 0, ((oct & 2U) != 0U) ? sy : 0, ((oct & 4U) != 0U) ? sz : 0};
    probe_voxel(d_off, ctx);
  }
  double opp_gap = ctx.s_vox;
  for (std::size_t ax = 0U; ax < types::kVec3Dim; ++ax) {
    const double q = ctx.q_loc[ax];
    opp_gap = std::min(opp_gap, (q >= half_voxel_size_) ? q : (ctx.s_vox - q));
  }
  if (ctx.res.count == k && ctx.res.items[k - 1U].dist_sq_m2 <= sq(opp_gap)) {
    return types::Result<KnnResult>::ok(ctx.res);
  }
  for (std::int32_t idx = 0; idx < kNbrGridSize; ++idx) {
    const std::int32_t dx = (idx % 3) - 1, dy = ((idx / 3) % 3) - 1, dz = (idx / (3 * 3)) - 1;
    if (dx < 0 || dy < 0 || dz < 0) {
      probe_voxel(VoxelKey{dx * sx, dy * sy, dz * sz}, ctx);
    }
  }
  return types::Result<KnnResult>::ok(ctx.res);
}

std::uint32_t OctVoxMap::prune_outside(const types::Vec3<types::FrameO> & center_o) noexcept
{
  const bool check_xy = cfg_.window_half_xy_m > 0.0, check_z = cfg_.window_half_z_m > 0.0;
  if (!initialized_ || (!check_xy && !check_z) || !is_finite_vec(center_o)) {
    return 0U;
  }
  std::uint32_t pruned = 0U, cur = lru_tail_;
  while (cur != kInvalidSlot) {
    const std::uint32_t prev = cells_[cur].lru_prev;
    const VoxelKey & key = cells_[cur].key;
    const double vx = (static_cast<double>(key.ix) + kHalf) * cfg_.voxel_size_m;
    const double vy = (static_cast<double>(key.iy) + kHalf) * cfg_.voxel_size_m;
    const double vz = (static_cast<double>(key.iz) + kHalf) * cfg_.voxel_size_m;
    const bool out_xy = check_xy && ((std::abs(vx - center_o.x()) > cfg_.window_half_xy_m) ||
                                     (std::abs(vy - center_o.y()) > cfg_.window_half_xy_m));
    if (out_xy || (check_z && std::abs(vz - center_o.z()) > cfg_.window_half_z_m)) {
      evict_slot(cur);
      ++pruned;
    }
    cur = prev;
  }
  return pruned;
}
// RT_HOT_END

MapStats OctVoxMap::stats() const noexcept
{
  const std::size_t pool_b =
    (cells_.size() * sizeof(OctVoxCell)) + (buckets_.size() * sizeof(std::uint32_t));
  const std::size_t snap_b =
    (static_cast<std::size_t>(active_voxels_) * (sizeof(VoxelKey) + kSnapHdrBytes)) +
    (static_cast<std::size_t>(active_points_) *
     (kSnapHdrBytes + (types::kVec3Dim * sizeof(float))));
  return MapStats{
    active_voxels_,
    active_points_,
    cfg_.pool_capacity,
    static_cast<std::uint32_t>(buckets_.size()),
    eviction_count_,
    sizeof(OctVoxCell),
    pool_b,
    snap_b};
}

}  // namespace uav_odom::map
