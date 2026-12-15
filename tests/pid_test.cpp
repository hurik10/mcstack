#include "mcstack/pid.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace mcstack {
namespace {
Pid makePid(PidGains gains) { return Pid(gains, Force{-10.0}, Force{10.0}); }

TEST(Pid, RejectsInvalidGain) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  for (const double bad : {-1.0, nan, inf, -inf}) {
    EXPECT_THROW(makePid(PidGains{.kp = bad}), std::invalid_argument);
    EXPECT_THROW(makePid(PidGains{.ki = bad}), std::invalid_argument);
    EXPECT_THROW(makePid(PidGains{.kd = bad}), std::invalid_argument);
  }
}

TEST(Pid, RejectsInvalidLimits) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  EXPECT_THROW(Pid(PidGains{}, Force{10.0}, Force{-10.0}), std::invalid_argument);  // min > max
  EXPECT_THROW(Pid(PidGains{}, Force{5.0}, Force{5.0}), std::invalid_argument);     // min = max
  EXPECT_THROW(Pid(PidGains{}, Force{nan}, Force{10.0}), std::invalid_argument);
  EXPECT_THROW(Pid(PidGains{}, Force{-10.0}, Force{nan}), std::invalid_argument);
  EXPECT_THROW(Pid(PidGains{}, Force{-inf}, Force{10.0}), std::invalid_argument);
  EXPECT_THROW(Pid(PidGains{}, Force{-10.0}, Force{inf}), std::invalid_argument);
}

TEST(Pid, AcceptsAsymmetricLimits) {
  EXPECT_NO_THROW(Pid(PidGains{}, Force{-5.0}, Force{20.0}));
  EXPECT_NO_THROW(Pid(PidGains{}, Force{-20.0}, Force{-5.0}));  // both negative is still valid
}

TEST(Pid, AcceptsZeroGains) { EXPECT_NO_THROW(makePid(PidGains{})); }

TEST(Pid, RejectsInvalidTimeStep) {
  Pid pid(PidGains{.kp = 1.0}, Force{-10.0}, Force{10.0});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double dt : {0.0, -0.1, nan, inf, -inf}) {
    SCOPED_TRACE(dt);
    EXPECT_THROW(pid.compute(Position{1.0}, Position{0.0}, Seconds{dt}), std::invalid_argument);
  }
}

TEST(Pid, AcceptsSmallPositiveTimeStep) {
  Pid pid(PidGains{.kp = 1.0}, Force{-10.0}, Force{10.0});

  EXPECT_NO_THROW(pid.compute(Position{1.0}, Position{0.0}, Seconds{1e-9}));
}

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

TEST(Pid, RejectsNonFiniteInput) {
  Pid pid(PidGains{.kp = 1.0}, Force{-10.0}, Force{10.0});
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double target : {nan, inf, -inf}) {
    SCOPED_TRACE(target);
    EXPECT_THROW(pid.compute(Position{target}, Position{0.0}, Seconds{0.01}),
                 std::invalid_argument);
  }
  for (const double position : {nan, inf, -inf}) {
    SCOPED_TRACE(position);
    EXPECT_THROW(pid.compute(Position{1.0}, Position{position}, Seconds{0.01}),
                 std::invalid_argument);
  }
}
TEST(Pid, AcceptsNegativeAndZeroInput) {
  Pid pid(PidGains{.kp = 1.0}, Force{-10.0}, Force{10.0});

  EXPECT_NO_THROW(pid.compute(Position{-1.0}, Position{-2.0}, Seconds{0.01}));
  EXPECT_NO_THROW(pid.compute(Position{0.0}, Position{0.0}, Seconds{0.01}));
}

TEST(Pid, IntegratesError) {
  Pid pid(PidGains{.ki = 10.0}, Force{-100.0}, Force{100.0});

  const Force first = pid.compute(Position{1.0}, Position{0.0}, Seconds{0.1});
  const Force second = pid.compute(Position{1.0}, Position{0.0}, Seconds{0.1});

  EXPECT_NEAR(first.value, 1.0, 1e-9);
  EXPECT_NEAR(second.value, 2.0, 1e-9);
}

TEST(Pid, DoesNotWindUp) {
  Pid pid(PidGains{.kp = 100.0, .ki = 100.0}, Force{-10.0}, Force{10.0});

  for (int i = 0; i < 100; ++i) {
    pid.compute(Position{1.0}, Position{0.0}, Seconds{0.01});
  }
  const Force force = pid.compute(Position{1.0}, Position{1.01}, Seconds{0.01});
  EXPECT_NEAR(force.value, -1.01, 1e-9);
}

TEST(Pid, DerivativeOpposesMotion) {
  Pid pid(PidGains{.kd = 1.0}, Force{-100.0}, Force{100.0});

  pid.compute(Position{0.0}, Position{0.0}, Seconds{0.1});
  const Force force = pid.compute(Position{0.0}, Position{0.5}, Seconds{0.1});

  EXPECT_NEAR(force.value, -5.0, 1e-9);
}

TEST(Pid, FirstCallHasNoDerivative) {
  Pid pid(PidGains{.kd = 10.0}, Force{-100.0}, Force{100.0});

  const Force force = pid.compute(Position{5.0}, Position{5.0}, Seconds{0.1});

  EXPECT_NEAR(force.value, 0.0, 1e-9);
}

TEST(Pid, NoKickOnTargetStep) {
  Pid pid(PidGains{.kd = 10.0}, Force{-100.0}, Force{100.0});

  pid.compute(Position{0.0}, Position{0.0}, Seconds{0.1});
  const Force force = pid.compute(Position{1.0}, Position{0.0}, Seconds{0.1});

  EXPECT_NEAR(force.value, 0.0, 1e-9);
}

TEST(Pid, ResetClearsIntegral) {
  Pid pid(PidGains{.ki = 10.0}, Force{-100.0}, Force{100.0});

  pid.compute(Position{1.0}, Position{0.0}, Seconds{0.1});
  pid.compute(Position{1.0}, Position{0.0}, Seconds{0.1});
  pid.reset();
  const Force force = pid.compute(Position{1.0}, Position{0.0}, Seconds{0.1});

  EXPECT_NEAR(force.value, 1.0, 1e-9);
}

TEST(Pid, ResetClearsPreviousPosition) {
  Pid pid(PidGains{.kd = 1.0}, Force{-100.0}, Force{100.0});

  pid.compute(Position{0.0}, Position{0.0}, Seconds{0.1});
  pid.reset();
  const Force force = pid.compute(Position{0.0}, Position{0.5}, Seconds{0.1});

  EXPECT_NEAR(force.value, 0.0, 1e-9);
}

TEST(Pid, ResetKeepsConfiguration) {
  Pid pid(PidGains{.kp = 2.0}, Force{-100.0}, Force{100.0});

  pid.compute(Position{3.0}, Position{1.0}, Seconds{0.1});
  pid.reset();
  const Force force = pid.compute(Position{3.0}, Position{1.0}, Seconds{0.1});

  EXPECT_NEAR(force.value, 4.0, 1e-9);
}

}  // namespace
}  // namespace mcstack