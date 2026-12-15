#include "mcstack/mass_damper_axis.hpp"

#include <cmath>
#include <stdexcept>

#include "mcstack/units.hpp"

namespace mcstack {

MassDamperAxis::MassDamperAxis(double mass, double damping) : mass_(mass), damping_(damping) {
  if (!std::isfinite(mass_) || mass_ <= 0.0) {
    throw std::invalid_argument("mass must be finite and > 0");
  }
  if (!std::isfinite(damping_) || damping_ < 0.0) {
    throw std::invalid_argument("damping must be finite and >= 0");
  }
}

void MassDamperAxis::step(Force force, Seconds dt) {
  if (!std::isfinite(force.value)) {
    throw std::invalid_argument("force must be finite");
  }
  if (!std::isfinite(dt.value) || dt.value <= 0.0) {
    throw std::invalid_argument("dt must be finite and > 0");
  }
  const double acceleration = (force.value - (damping_ * velocity_)) / mass_;
  position_ += velocity_ * dt.value;
  velocity_ += acceleration * dt.value;
}

}  // namespace mcstack