#include <iostream>

#include "mcstack/saturate.hpp"

int main() {
  const double requested_torque = 12.5;  // Nm
  const double max_torque = 10.0;        // Nm

  const double torque = mcstack::saturate(requested_torque, -max_torque, max_torque);

  std::cout << "Requested " << requested_torque << " Nm, limited to " << torque << " Nm\n";
  return 0;
}
