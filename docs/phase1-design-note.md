# Phase 1 design note

## Goal
Build a closed-loop position step response of one axis, unit-tested, written to CSV and plotted.

## Signal flow

```
target ──(+)── e ──> [ Pid ] ── F ──> [ MassDamperAxis ] ──┬──> position
         (−)                                               │
          └────────────────────────────────────────────────┘
```

The position is subtracted from the target. The resulting error drives the Pid, and the Pid output F is the input of the axis.

## Requirements

| ID | Requirement | Why |
| --- | --- | --- |
| R1 | The Pid shall never return an output outside its configured limits. | A real actuator has a force limit. |
| R2 | The Pid shall reject a time step that is zero, negative or not finite. | D divides by dt; a negative dt integrates backwards. |
| R3 | The Pid shall reject a target or position that is not finite. | One NaN would stay in the integrator until reset. |
| R4 | The Pid shall reject gains that are negative or not finite, and limits without min < max. | Fail at construction, not while running. |
| R5 | The Pid shall compute a force from target position, measured position and dt. | Defines the interface. |
| R6 | The Pid shall not integrate while the output is saturated and the error would push it further into saturation. | Prevents windup. |
| R7 | The Pid shall compute the D term from the measured position, and set it to 0 on the first call. | No derivative kick on a target step. |
| R8 | After reset(), the Pid shall behave like a newly constructed one with the same configuration. | No leftover state after a stop or fault. |
| R9 | When a force F acts for dt, the MassDamperAxis shall update position and velocity according to m·a + d·v = F. | Defines the plant. |
| R10 | The MassDamperAxis shall reject mass ≤ 0, damping < 0 and non-finite values. | m = 0 divides by zero; d < 0 adds energy. |
| R11 | The public interfaces shall use distinct types for position, velocity, force and time. | Swapped arguments become compile errors. |

**What reset() does:** it clears the controller's memory (integral and previous position). It does not change gains or limits, and it does not move the axis. Without it, re-enabling an axis would start with an old integral (a force jump) and an old previous position (a D spike).

## Interface signals

| Value | From → to | Unit | Type | Why |
| --- | --- | --- | --- | --- |
| target | caller → Pid | m | `Position` | Could be swapped with dt |
| position | axis → Pid | m | `Position` | Same quantity as the target |
| force | Pid → axis | N | `Force` | Must not be read as a position |
| dt | caller → Pid, axis | s | `Seconds` | ms and s are easily confused |
| velocity | axis → caller | m/s | `Velocity` | Could be read as a position |
| output limits | caller → Pid | N | `Force` | Same quantity as the output |
| kp, ki, kd | caller → Pid | mixed | `PidGains` | Named fields make swaps visible |
| mass, damping | caller → axis | kg, N·s/m | `double` | Set once, validated in the constructor |
| error, integral | inside Pid | m, N | `double` | Never leaves the class |

Must not compile: `compute(dt, target, position)`, `axis.step(position, dt)`, `Position p = 1.0;`.

Types do not catch a swap of target and position. A closed-loop test must check that the axis moves toward the target.

## Design decisions

| Decision | Chosen | Alternative | Why chosen | Cost |
| --- | --- | --- | --- | --- |
| Invalid input | Throw `std::invalid_argument` | `assert`, silent correction | No invalid object can exist; testable with `EXPECT_THROW` | Exceptions need a second look for the real-time path (phase 5) |
| Anti-windup | Conditional integration | Clamp, back-calculation | No extra parameter, easy to test | Switches abruptly |
| D term | From the position difference | From the error; from measured velocity | No kick; needs only position, like an encoder | One stored value; amplifies noise on real hardware |
| Stored integral | Finished I term in N | Integral of the error | Comparable with the limits; changing ki causes no jump | None relevant here |
| Previous position | `std::optional<double>` | Value plus `bool` flag | "No value yet" is part of the type, so the two can't get out of step | One new type to learn |
| Strong types | Own small structs | Plain `double`, units library | Few quantities; shows the technique | No unit arithmetic |
| Where types apply | Public interfaces; `double` inside | Types everywhere | Safety at the boundaries, simple maths | `.value` at the boundary |
| Gains | `PidGains` struct | Three `double` arguments | Designated initializers name each gain | One more type |
| Operators | None yet | Full arithmetic | No code needs them | Added when needed |
| State ownership | Pid owns controller memory, axis owns position and velocity | Shared state | Each class can be tested alone | The caller connects them |

## Invariants

| Class | Invariant | On violation |
| --- | --- | --- |
| Pid | kp, ki, kd finite and ≥ 0 | throw in constructor |
| Pid | outputMin < outputMax, both finite | throw in constructor |
| Pid | integral is finite | protected by R2 and R3 |
| MassDamperAxis | mass finite and > 0 | throw in constructor |
| MassDamperAxis | damping finite and ≥ 0 | throw in constructor |

A gain of 0 is valid (a P controller has ki = kd = 0). Damping 0 is valid (a pure mass).

## Classes

```cpp
#include <cmath>
#include <optional>
#include <stdexcept>

// units.hpp
struct Position { explicit constexpr Position(double v) : value(v) {} double value; };  // m
struct Velocity { explicit constexpr Velocity(double v) : value(v) {} double value; };  // m/s
struct Force    { explicit constexpr Force(double v) : value(v) {} double value; };     // N
struct Seconds  { explicit constexpr Seconds(double v) : value(v) {} double value; };   // s

struct PidGains { double kp{0.0}; double ki{0.0}; double kd{0.0}; };

class Pid {
 public:
  Pid(PidGains gains, Force outputMin, Force outputMax)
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

  Force compute(Position target, Position position, Seconds dt);  // not const: changes state
  void reset();

 private:
  static bool isNonNegative(double x) { return std::isfinite(x) && x >= 0.0; }

  double kp_;
  double ki_;
  double kd_;
  double outputMin_;
  double outputMax_;
  double integral_{0.0};
  std::optional<double> previousPosition_;
};

class MassDamperAxis {
 public:
  MassDamperAxis(double mass, double damping) : mass_(mass), damping_(damping) {
    if (!std::isfinite(mass) || mass <= 0.0) {
      throw std::invalid_argument("mass must be positive");
    }
    if (!std::isfinite(damping) || damping < 0.0) {
      throw std::invalid_argument("damping must be >= 0");
    }
  }

  void step(Force force, Seconds dt);
  Position position() const { return Position{position_}; }  // const: only reads
  Velocity velocity() const { return Velocity{velocity_}; }

 private:
  double mass_;
  double damping_;
  double position_{0.0};
  double velocity_{0.0};
};
```

`SimClock`: open, step 4.

## Behaviour (pseudocode)

The pseudocode uses the plain numbers inside the types (`.value`).

```
Pid::compute(target, position, dt):
    reject invalid dt, target, position            // before any state changes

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
    return clamp(P + integral + D, outputMin, outputMax)

Pid::reset():
    integral = 0
    previousPosition = empty

MassDamperAxis::step(force, dt):
    reject invalid force, dt
    a = (force - damping * velocity) / mass
    position = position + velocity * dt            // old velocity: explicit Euler
    velocity = velocity + a * dt
```

## Explicit Euler stability

Without force, v(n+1) = (1 − d/m · dt) · v(n).

| Time step | Behaviour |
| --- | --- |
| dt < m/d | Smooth decay |
| m/d < dt < 2m/d | Sign flips every step, but decays |
| dt = 2m/d | Sign flips, constant size |
| dt > 2m/d | Grows without bound |

Proposed values: m = 1 kg, d = 10 N·s/m gives a limit of 0.2 s, so dt = 1 ms is safe. This covers the plant alone; with the controller in the loop, stability also depends on the gains.

## Open points
- SimClock and CSV output (questions 6 and 8): step 4
- Test cases: step 5