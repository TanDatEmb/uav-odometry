// Airframe radius cut (M5, ADR-0007): drop a point when |p - c_body| <= r_body.
#pragma once
#include <array>
#include <cstddef>

#include "odom_core/types/frames.hpp"
#include "odom_core/types/result.hpp"

namespace uav_odom::preprocess
{

// Ball around the airframe centre in {L}. c_body and r_body_m are physical dimensions of one
// airframe with no default: build it only through make_body_ball and never change it after.
struct BodyBall
{
  types::Vec3<types::FrameL> c_body{};
  double r_body_m{0.0};
};

// Refuses non-finite values and r_body_m outside (r_min, r_max) of the generated M15 header.
[[nodiscard]] types::Result<BodyBall> make_body_ball(
  const std::array<double, types::kVec3Dim> & c_body_l_m, double r_body_m) noexcept;

[[nodiscard]] bool is_body_point(
  const BodyBall & ball, const types::Vec3<types::FrameL> & p) noexcept;

// Compacts `pts` in place, keeps order, returns the number of points kept. A point with a
// non-finite coordinate is dropped too (it cannot be registered), so no NaN reaches the map.
[[nodiscard]] std::size_t drop_body_points(
  const BodyBall & ball, types::Vec3<types::FrameL> * pts, std::size_t count) noexcept;

}  // namespace uav_odom::preprocess
