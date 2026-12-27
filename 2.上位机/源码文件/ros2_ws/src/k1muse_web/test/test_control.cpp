#include "k1muse_web/control.hpp"
#include <gtest/gtest.h>
#include <limits>
using k1muse_web::ManualInput;
TEST(Manual, DeadlineSequenceAndFreshEnable) {
  ManualInput in;
  EXPECT_FALSE(in.accept(1, .1, 0, 0, 1));
  in.enable(1);
  EXPECT_TRUE(in.accept(1, .1, 0, 0, 1.05));
  EXPECT_FALSE(in.accept(1, -.1, 0, 0, 1.10));
  EXPECT_FALSE(in.expired(1.249));
  EXPECT_TRUE(in.expired(1.251));
  in.disable();
  EXPECT_FALSE(in.accept(2, .1, 0, 0, 1.3));
  in.enable(2);
  EXPECT_FALSE(in.accept(1, .1, 0, 0, 2));
  EXPECT_TRUE(in.accept(2, 0, 0, 0, 2));
}
TEST(Manual, BoundsAndInvalidFramesDoNotRenew) {
  ManualInput in; in.enable(1);
  ASSERT_TRUE(in.accept(1, 3, 4, 2, 1));
  EXPECT_NEAR(std::hypot(in.x, in.y), .20, 1e-12);
  EXPECT_DOUBLE_EQ(in.yaw, .6);
  EXPECT_FALSE(in.accept(2, std::numeric_limits<double>::quiet_NaN(), 0, 0, 1.1));
  EXPECT_TRUE(in.expired(1.201));
}
