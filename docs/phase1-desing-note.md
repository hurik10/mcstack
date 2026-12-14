# phase design Note

## Goal
In this phase we want to build a closed-loop step response of one axis, tested and plotted.

## Design questions your note should answer
1.  Which values does Pid get once at construction, and which arrive every cycle?
    Once: kp, ki, kd and the output limits.
    Every cycle: target, measured position and dt. Velocity is optional (useful for the D term, step 2).
    don't need acceleration.
2.  Which invariants does each constructor guarantee, and what happens on invalid input?
3.  Which anti-windup method do you use (integrator clamp, conditional integration, back-calculation), and why?
    conditional integration
4.  Is the D term computed from the error or the measurement? What happens on the very first call?
    from the measurement. First call: with a difference quotient there is no previous value yet. Set D = 0 then, rather than pretending the previous value was 0.
5.  Which quantities get their own type, which operators do they need, and what must not compile?
    Step me thorugh this answer, here I have some missing knowledge
6.  How does SimClock avoid accumulating floating-point error over many steps?
    using int? explain
7.  For your mass and damping, how large may the time step be before explicit Euler becomes unstable?
The velocity equation is:
$$\dot{v} = -\frac{c}{m}v$$

Applying explicit Euler ($v_{n+1} = v_n + dt \cdot \dot{v}_n$) gives:
$$v_{n+1} = \left(1 - \frac{c}{m}dt\right)v_n$$

For the velocity to decay without blowing up, the amplification factor must satisfy $\left|1 - \frac{c}{m}dt\right| < 1$:

* **Oscillation threshold ($dt > \frac{m}{c}$):** Velocity reverses sign every step (unphysical jitter, though still bounded).
* **Instability threshold ($dt \ge \frac{2m}{c}$):** Velocity grows larger in magnitude every step and explodes to infinity.
8.  Who writes the CSV file, given that core/ does no file I/O?
    explain? what this mean

## Requirements
- The Pid shall never return an output outside its configured limits.
- The Pid shall reject a time step that is zero or negative.
- The Pid shall reject gains that are negative or not finite, and limits without min < max.
- The Pid shall compute a force from target position, measured position and dt.
  When a force F acts for dt, the MassDamperAxis shall update velocity and position according to m·a + d·v = F.
- The MassDamperAxis shall reject mass ≤ 0, damping < 0 and non-finite values.
- Windup
- Reset


##  Classes
class Pid {
 public:
  Pid(double kp, double ki, double kd, double outputMin, double outputMax)
      : kp_(kp), ki_(ki), kd_(kd), outputMin_(outputMin), outputMax_(outputMax) {
    if (!isNonNegative(kp) || !isNonNegative(ki) || !isNonNegative(kd)) {
      throw std::invalid_argument("gains must be finite and >= 0");
    }
    if (!std::isfinite(outputMin) || !std::isfinite(outputMax) || outputMin >= outputMax) {
      throw std::invalid_argument("limits must be finite with min < max");
    }
  }

 private:
  static bool isNonNegative(double x) { return std::isfinite(x) && x >= 0.0; }

  double kp_;
  double ki_;
  double kd_;
  double outputMin_;
  double outputMax_;
  double integral_{0.0};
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

 private:
  double mass_;
  double damping_;
  double position_{0.0};
  double velocity_{0.0};
};

SimClock()
compute() {
    e     = target - position
    P     = kp * e
    I     = I + ki * e * dt
    D     = kd * (e - e_previous) / dt
    u     = P + I + D
    u_out = clamp(u, outputMin, outputMax)
}
##  Interfaces
MassDamperAxis output is subtracted from the manipulated variable and is input for the PidController

##  Test cases
I need help for this part
