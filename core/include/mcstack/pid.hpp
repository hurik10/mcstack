#pragma once

#include "mcstack/units.hpp"

namespace mcstack {

struct PidGains {
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
};

class Pid {
 public:
  Pid(PidGains gains, Force outputMin, Force outputMax);

  Force compute(Position target, Position position, Seconds dt);

 private:
  double kp_;
  double ki_;
  double kd_;
  double outputMin_;
  double outputMax_;
  double integral_{0.0};
  static bool isNonNegative(double x);
};

}  // namespace mcstack