#pragma once

#include "mcstack/units.hpp"

namespace mcstack {

class MassDamperAxis {
 public:
  MassDamperAxis(double mass, double dampin);

  void step(Force force, Seconds dt);
  Position position() const { return Position{position_}; }
  Velocity velocity() const { return Velocity{velocity_}; }

 private:
  double mass_;
  double damping_;
  double position_{0.0};
  double velocity_{0.0};
};

}  // namespace mcstack