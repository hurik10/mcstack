#include "mcstack/mass_damper_axis.hpp"

#include "mcstack/units.hpp"

namespace mcstack {

MassDamperAxis::MassDamperAxis(double mass, double damping) : mass_(mass), damping_(damping) {}

void MassDamperAxis::step(Force force, Seconds dt) {
  const double acceleration = (force.value - (damping_ * velocity_)) / mass_;
  position_ += velocity_ * dt.value;
  velocity_ += acceleration * dt.value;
}

}  // namespace mcstack