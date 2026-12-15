#include "mcstack/mass_damper_axis.hpp"

#include <gtest/gtest.h>

namespace mcstack {
namespace {

TEST(MassDamperAxis, ForceAccelerates) {
  MassDamperAxis axis(2.0, 0.0);

  axis.step(Force{4.0}, Seconds{0.1});
  EXPECT_NEAR(axis.position().value, 0.0, 1e-9);
  EXPECT_NEAR(axis.velocity().value, 0.2, 1e-9);

  axis.step(Force{4.0}, Seconds{0.1});
  EXPECT_NEAR(axis.position().value, 0.02, 1e-9);
  EXPECT_NEAR(axis.velocity().value, 0.4, 1e-9);
}

TEST(MassDamperAxis, DampingSlows) {
  MassDamperAxis axis(1.0, 10.0);

  axis.step(Force{10.0}, Seconds{0.1});
  axis.step(Force{0.0}, Seconds{0.1});

  EXPECT_NEAR(axis.position().value, 0.1, 1e-9);
  EXPECT_NEAR(axis.velocity().value, 0.0, 1e-9);
}

TEST(MassDamperAxis, RejectsInvalidParameters) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();

  for (const double mass : {0.0, -1.0, nan, inf}) {
    SCOPED_TRACE(mass);
    EXPECT_THROW(MassDamperAxis(mass, 10.0), std::invalid_argument);
  }
  for (const double damping : {-1.0, nan, inf}) {
    SCOPED_TRACE(damping);
    EXPECT_THROW(MassDamperAxis(1.0, damping), std::invalid_argument);
  }
}

TEST(MassDamperAxis, AcceptsZeroDamping) { EXPECT_NO_THROW(MassDamperAxis(1.0, 0.0)); }

TEST(MassDamperAxis, StepRejectsInvalidInput) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  MassDamperAxis axis(1.0, 10.0);

  for (const double force : {nan, inf, -inf}) {
    SCOPED_TRACE(force);
    EXPECT_THROW(axis.step(Force{force}, Seconds{0.1}), std::invalid_argument);
  }
  for (const double dt : {0.0, -0.1, nan, inf, -inf}) {
    SCOPED_TRACE(dt);
    EXPECT_THROW(axis.step(Force{10.0}, Seconds{dt}), std::invalid_argument);
  }
}

TEST(MassDamperAxis, RejectedStepDoesNotChangeState) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  MassDamperAxis axis(2.0, 0.0);

  axis.step(Force{4.0}, Seconds{0.1});
  EXPECT_THROW(axis.step(Force{nan}, Seconds{0.1}), std::invalid_argument);

  EXPECT_NEAR(axis.position().value, 0.0, 1e-9);
  EXPECT_NEAR(axis.velocity().value, 0.2, 1e-9);
}

}  // namespace
}  // namespace mcstack