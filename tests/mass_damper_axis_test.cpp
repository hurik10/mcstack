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

}  // namespace
}  // namespace mcstack