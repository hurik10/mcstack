#pragma once

namespace mcstack {
struct Position {
  explicit constexpr Position(double v) : value(v) {}
  double value;
};  // m

struct Velocity {
  explicit constexpr Velocity(double v) : value(v) {}
  double value;
};  // m/s

struct Force {
  explicit constexpr Force(double v) : value(v) {}
  double value;
};  // N

struct Seconds {
  explicit constexpr Seconds(double v) : value(v) {}
  double value;
};  // s

}  // namespace mcstack