// Compile-time frame tags and right-to-left transforms T_<dst>_from_<src> (M1, F1, rule 20).
#pragma once
#include <array>
#include <cstddef>
namespace uav_odom::types
{
struct FrameL;
struct FrameI;
struct FrameB;
struct FrameS;
struct FrameO;
struct FrameE;
struct FrameF;
inline constexpr std::size_t kVec3Dim = 3U, kMat3Size = 9U;
template <typename FrameTag>
struct [[nodiscard]] Vec3
{
  std::array<double, kVec3Dim> data{0.0, 0.0, 0.0};
  [[nodiscard]] constexpr double x() const noexcept { return data[0]; }
  [[nodiscard]] constexpr double y() const noexcept { return data[1]; }
  [[nodiscard]] constexpr double z() const noexcept { return data[2]; }
  constexpr Vec3 operator+(const Vec3 & o) const noexcept
  {
    return Vec3{{data[0] + o.data[0], data[1] + o.data[1], data[2] + o.data[2]}};
  }
  constexpr Vec3 operator-(const Vec3 & o) const noexcept
  {
    return Vec3{{data[0] - o.data[0], data[1] - o.data[1], data[2] - o.data[2]}};
  }
};
template <typename DstTag, typename SrcTag>
struct [[nodiscard]] Transform
{
  std::array<double, kMat3Size> r_mat{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  Vec3<DstTag> t_m{};
};
template <typename Dst, typename Src>
constexpr Vec3<Dst> operator*(const Transform<Dst, Src> & tf, const Vec3<Src> & vec) noexcept
{
  Vec3<Dst> out{};
  for (std::size_t row = 0U; row < kVec3Dim; ++row) {
    const std::size_t idx = row * kVec3Dim;
    out.data[row] = tf.r_mat[idx] * vec.data[0] + tf.r_mat[idx + 1U] * vec.data[1] +
                    tf.r_mat[idx + 2U] * vec.data[2] + tf.t_m.data[row];
  }
  return out;
}
template <typename CTag, typename BTag, typename ATag>
constexpr Transform<CTag, ATag> operator*(
  const Transform<CTag, BTag> & lhs, const Transform<BTag, ATag> & rhs) noexcept
{
  Transform<CTag, ATag> out{};
  for (std::size_t row = 0U; row < kVec3Dim; ++row) {
    const std::size_t base = row * kVec3Dim;
    for (std::size_t col = 0U; col < kVec3Dim; ++col) {
      out.r_mat[base + col] = lhs.r_mat[base] * rhs.r_mat[col] +
                              lhs.r_mat[base + 1U] * rhs.r_mat[kVec3Dim + col] +
                              lhs.r_mat[base + 2U] * rhs.r_mat[(2U * kVec3Dim) + col];
    }
  }
  out.t_m = lhs * rhs.t_m;
  return out;
}
}  // namespace uav_odom::types
