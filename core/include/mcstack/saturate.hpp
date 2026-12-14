#pragma once

namespace mcstack {

// Limits value to the range [lower, upper].
// Throws std::invalid_argument if lower > upper.
double saturate(double value, double lower, double upper);

}  // namespace mcstack
