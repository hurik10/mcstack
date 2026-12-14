#include "mcstack/saturate.hpp"

#include <stdexcept>

namespace mcstack {

double saturate(double value, double lower, double upper) {
  if (lower > upper) {
    throw std::invalid_argument("saturate: lower limit is above upper limit");
  }
  if (value < lower) {
    return lower;
  }
  if (value > upper) {
    return upper;
  }
  return value;
}

}  // namespace mcstack
