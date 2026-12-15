#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>

#include "odom_core/preprocess/body_filter.hpp"
#include "odom_core/types/params_generated.hpp"

using namespace uav_odom;
using preprocess::BodyBall;
using preprocess::drop_body_points;
using preprocess::is_body_point;
using preprocess::make_body_ball;
using types::ErrorCode;
using types::FrameL;
using types::Vec3;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kInf = std::numeric_limits<double>::infinity();

BodyBall ball_at(double cx, double cy, double cz, double r)
{
  const auto res = make_body_ball({cx, cy, cz}, r);
  EXPECT_TRUE(res.is_ok());
  return res.value();
}
}  // namespace

TEST(M5BodyBall, InsideDroppedOutsideKeptBoundaryDropped)
{
  const BodyBall ball = ball_at(0.0, 0.0, 0.0, 0.5);
  EXPECT_TRUE(is_body_point(ball, Vec3<FrameL>{{0.3, 0.0, 0.0}}));
  EXPECT_TRUE(is_body_point(ball, Vec3<FrameL>{{0.5, 0.0, 0.0}}));  // |p - c| == r is dropped
  EXPECT_FALSE(is_body_point(ball, Vec3<FrameL>{{0.5001, 0.0, 0.0}}));
  EXPECT_FALSE(is_body_point(ball, Vec3<FrameL>{{0.0, 0.0, -2.0}}));
}

TEST(M5BodyBall, CentreIsTheAirframeNotTheLidar)
{
  // Off-centre mount: LiDAR 0.4 m above the airframe centre, radius 0.5.
  const BodyBall ball = ball_at(0.0, 0.0, -0.4, 0.5);
  EXPECT_TRUE(is_body_point(ball, Vec3<FrameL>{{0.0, 0.0, -0.8}}));   // 0.4 from centre
  EXPECT_FALSE(is_body_point(ball, Vec3<FrameL>{{0.0, 0.0, 0.45}}));  // 0.85 from centre
  // The same point is inside a ball centred on the LiDAR: the near side would lose it.
  EXPECT_TRUE(is_body_point(ball_at(0.0, 0.0, 0.0, 0.5), Vec3<FrameL>{{0.0, 0.0, 0.45}}));
}

TEST(M5BodyBall, DropCompactsInPlaceKeepingOrder)
{
  const BodyBall ball = ball_at(0.0, 0.0, 0.0, 0.5);
  std::array<Vec3<FrameL>, 5> pts{
    {{{0.1, 0.0, 0.0}},
     {{1.0, 0.0, 0.0}},
     {{0.0, 0.2, 0.0}},
     {{0.0, 3.0, 0.0}},
     {{0.0, 0.0, 9.0}}}};
  const std::size_t kept = drop_body_points(ball, pts.data(), pts.size());
  ASSERT_EQ(kept, 3U);
  EXPECT_DOUBLE_EQ(pts[0].x(), 1.0);
  EXPECT_DOUBLE_EQ(pts[1].y(), 3.0);
  EXPECT_DOUBLE_EQ(pts[2].z(), 9.0);
  EXPECT_EQ(drop_body_points(ball, pts.data(), 0U), 0U);
}

TEST(M5BodyBall, DropsNonFinitePointsAndToleratesNullInput)
{
  const BodyBall ball = ball_at(0.0, 0.0, 0.0, 0.5);
  std::array<Vec3<FrameL>, 4> pts{
    {{{kNan, 1.0, 1.0}}, {{1.0, 1.0, 1.0}}, {{kInf, 0.0, 0.0}}, {{0.0, -kInf, 2.0}}}};
  ASSERT_EQ(drop_body_points(ball, pts.data(), pts.size()), 1U);
  EXPECT_DOUBLE_EQ(pts[0].x(), 1.0);
  EXPECT_EQ(drop_body_points(ball, nullptr, 7U), 0U);
}

TEST(M5BodyBall, RefusesUnsetNonFiniteAndOutOfRange)
{
  EXPECT_EQ(make_body_ball({0.0, 0.0, 0.0}, 0.0).error(), ErrorCode::kOutOfRange);  // unset
  EXPECT_EQ(make_body_ball({0.0, 0.0, 0.0}, params::kRMin.value).error(), ErrorCode::kOutOfRange);
  EXPECT_EQ(make_body_ball({0.0, 0.0, 0.0}, params::kRMax.value).error(), ErrorCode::kOutOfRange);
  EXPECT_EQ(make_body_ball({0.0, 0.0, 0.0}, -1.0).error(), ErrorCode::kOutOfRange);
  EXPECT_EQ(make_body_ball({0.0, 0.0, 0.0}, kNan).error(), ErrorCode::kNotFinite);
  EXPECT_EQ(make_body_ball({0.0, 0.0, 0.0}, kInf).error(), ErrorCode::kNotFinite);
  EXPECT_EQ(make_body_ball({kNan, 0.0, 0.0}, 0.5).error(), ErrorCode::kNotFinite);
  EXPECT_EQ(make_body_ball({0.0, kInf, 0.0}, 0.5).error(), ErrorCode::kNotFinite);
  EXPECT_TRUE(make_body_ball({0.0, 0.0, 0.0}, 0.5).is_ok());
}

// Must-fail: a valid but undersized radius lets airframe points into the map. The test counts
// them, so it reports FAIL on the undersized ball (the CI check is the inverted assertion).
TEST(M5BodyBall, MustFailUndersizedRadiusLeaksAirframePoints)
{
  // Propeller tips of a 0.45 m arm: ring of points at 0.45 m from the centre.
  std::array<Vec3<FrameL>, 64> ring{};
  for (std::size_t i = 0U; i < ring.size(); ++i) {
    const double a = 6.283185307179586 * static_cast<double>(i) / static_cast<double>(ring.size());
    ring[i] = Vec3<FrameL>{{0.45 * std::cos(a), 0.45 * std::sin(a), 0.0}};
  }
  auto leaked = [&](double r) {
    auto copy = ring;
    return drop_body_points(ball_at(0.0, 0.0, 0.0, r), copy.data(), copy.size());
  };
  EXPECT_EQ(leaked(0.5), 0U);            // radius covers the tips: nothing enters the map
  EXPECT_EQ(leaked(0.40), ring.size());  // undersized: all 64 airframe points leak
  EXPECT_NE(leaked(0.40), 0U) << "must-fail case: undersized radius is detected by the count";
}
