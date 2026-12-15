#include "mcstack/pid.hpp"

#include <gtest/gtest.h>

namespace mcstack {
namespace {

TEST(Pid, OutputIsLimitedToMaximum) {
  Pid pid(PidGains{.kp = 100.0}, Force{-10.0}, Force{10.0});

  const Force force = pid.compute(Position{1.0}, Position{0.0}, Seconds{0.001});

  EXPECT_DOUBLE_EQ(force.value, 10.0);
}

TEST(Pid, OutputIsLimitedToMinimum) {
  Pid pid(PidGains{.kp = 100.0}, Force{-10.0}, Force{10.0});

  const Force force = pid.compute(Position{-1.0}, Position{0.0}, Seconds{0.001});

  EXPECT_DOUBLE_EQ(force.value, -10.0);
}

TEST(Pid, ComputesProportionalForce) {
  Pid pid(PidGains{.kp = 2.0}, Force{-100.0}, Force{100.0});

  const Force force = pid.compute(Position{3.0}, Position{0.5}, Seconds{0.1});

  EXPECT_NEAR(force.value, 5.0, 1e-9);
}

}  // namespace
}  // namespace mcstack