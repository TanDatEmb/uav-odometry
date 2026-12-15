#include "odom_core/preprocess/body_filter.hpp"

#include <cmath>

#include "odom_core/types/params_generated.hpp"

namespace uav_odom::preprocess
{

types::Result<BodyBall> make_body_ball(
  const std::array<double, types::kVec3Dim> & c_body_l_m, double r_body_m) noexcept
{
  for (const double v : c_body_l_m) {
    if (!std::isfinite(v)) {
      return types::Result<BodyBall>::err(types::ErrorCode::kNotFinite);
    }
  }
  if (!std::isfinite(r_body_m)) {
    return types::Result<BodyBall>::err(types::ErrorCode::kNotFinite);
  }
  if (!(r_body_m > params::kRMin.value) || !(r_body_m < params::kRMax.value)) {
    return types::Result<BodyBall>::err(types::ErrorCode::kOutOfRange);
  }
  BodyBall ball{};
  ball.c_body = types::Vec3<types::FrameL>{c_body_l_m};
  ball.r_body_m = r_body_m;
  return types::Result<BodyBall>::ok(ball);
}

bool is_body_point(const BodyBall & ball, const types::Vec3<types::FrameL> & p) noexcept
{
  const types::Vec3<types::FrameL> d = p - ball.c_body;
  return (d.x() * d.x() + d.y() * d.y() + d.z() * d.z()) <= ball.r_body_m * ball.r_body_m;
}

std::size_t drop_body_points(
  const BodyBall & ball, types::Vec3<types::FrameL> * pts, std::size_t count) noexcept
{
  if (pts == nullptr) {
    return 0U;
  }
  std::size_t kept = 0U;
  for (std::size_t i = 0U; i < count; ++i) {
    const bool finite =
      std::isfinite(pts[i].x()) && std::isfinite(pts[i].y()) && std::isfinite(pts[i].z());
    if (finite && !is_body_point(ball, pts[i])) {
      pts[kept] = pts[i];
      ++kept;
    }
  }
  return kept;
}

}  // namespace uav_odom::preprocess
