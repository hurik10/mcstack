#include "mcstack/pid.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "mcstack/units.hpp"

namespace mcstack {
namespace {

void requireFinite(double value, const char* message) {
  if (!std::isfinite(value)) {
    throw std::invalid_argument(message);
  }
}

}  // namespace

bool Pid::isNonNegative(double x) { return std::isfinite(x) && x >= 0.0; }

Pid::Pid(PidGains gains, Force outputMin, Force outputMax)
    : kp_(gains.kp),
      ki_(gains.ki),
      kd_(gains.kd),
      outputMin_(outputMin.value),
      outputMax_(outputMax.value) {
  if (!isNonNegative(kp_) || !isNonNegative(ki_) || !isNonNegative(kd_)) {
    throw std::invalid_argument("gains must be finite and >= 0");
  }
  if (!std::isfinite(outputMin_) || !std::isfinite(outputMax_) || outputMin_ >= outputMax_) {
    throw std::invalid_argument("limits must be finite with min < max");
  }
}
Force Pid::compute(Position target, Position position, Seconds dt) {
  if (!std::isfinite(dt.value) || dt.value <= 0.0) {
    throw std::invalid_argument("dt must be finite and > 0");
  }
  requireFinite(target.value, "target must be finite");
  requireFinite(position.value, "position must be finite");

  const double error = target.value - position.value;
  const double proportional = kp_ * error;

  double derivative = 0.0;
  if (previousPosition_) {
    derivative = -kd_ * (position.value - *previousPosition_) / dt.value;
  }

  const double candidateIntegral = integral_ + (ki_ * error * dt.value);
  const double unlimited = proportional + candidateIntegral + derivative;
  const bool pushesFurther =
      (unlimited > outputMax_ && error > 0.0) || (unlimited < outputMin_ && error < 0.0);
  if (!pushesFurther) {
    integral_ = candidateIntegral;
  }

  previousPosition_ = position.value;

  const double output = proportional + integral_ + derivative;
  return Force{std::clamp(output, outputMin_, outputMax_)};
}

void Pid::reset() {
  integral_ = 0.0;
  previousPosition_.reset();
}

}  // namespace mcstack

/*
    e = target - position
    P = kp * e
    D = 0
    if previousPosition exists:
        D = -kd * (position - previousPosition) / dt

    candidateI = integral + ki * e * dt
    u = P + candidateI + D
    pushesFurther = (u > outputMax and e > 0) or (u < outputMin and e < 0)
    if not pushesFurther:
        integral = candidateI                      // decide first, then store

    previousPosition = position
    return clamp(P + integral + D, outputMin, outputMax) */

// = 0.0;
//   double integral = 0.0;
//   bool pushesFurther = false;

//   double candidateI = integral + (ki_ * error * dt.value);
//   double u = output + candidateI + D;
//   double D ;
//   pushesFurther = (u > outputMax_ and error > 0) or (u < outputMin_ and error < 0);
//   if (not pushesFurther) {
//     integral = candidateI;  // decide first, then store
//   }
//   // previousPosition = position
//   //    return Force{0.0};
//   //   return Force{u};
//   return Force{std::clamp(output + integral + D, outputMin_, outputMax_)}