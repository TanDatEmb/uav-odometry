#include <gtest/gtest.h>

#include "odom_core/build_info.hpp"

// Rule 10: odom_core must be built without exceptions and RTTI. If someone removes the flags,
// this test fails (the must-fail case of WP-M0-01 for the build configuration).
TEST(BuildInfo, CoreBuiltWithoutExceptionsAndRtti)
{
  const uav_odom::BuildInfo info = uav_odom::build_info();
  EXPECT_FALSE(info.exceptions_enabled);
  EXPECT_FALSE(info.rtti_enabled);
}

TEST(BuildInfo, SpecRevisionMatchesSourceOfTruth)
{
  EXPECT_EQ(uav_odom::build_info().spec_revision, 126U);
}
