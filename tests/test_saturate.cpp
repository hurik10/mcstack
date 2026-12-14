#include <gtest/gtest.h>

#include <stdexcept>

#include "mcstack/saturate.hpp"

TEST(Saturate, ValueInsideRangeIsUnchanged) {
  EXPECT_DOUBLE_EQ(mcstack::saturate(3.0, -10.0, 10.0), 3.0);
}

TEST(Saturate, ValueBelowRangeIsClampedToLower) {
  EXPECT_DOUBLE_EQ(mcstack::saturate(-12.0, -10.0, 10.0), -10.0);
}

TEST(Saturate, ValueAboveRangeIsClampedToUpper) {
  EXPECT_DOUBLE_EQ(mcstack::saturate(12.5, -10.0, 10.0), 10.0);
}

TEST(Saturate, InvalidLimitsThrow) {
  EXPECT_THROW(mcstack::saturate(0.0, 5.0, -5.0), std::invalid_argument);
}
