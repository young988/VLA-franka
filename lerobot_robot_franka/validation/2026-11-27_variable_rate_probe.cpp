#include <algorithm>
#include <iostream>
#include <optional>
#include <vector>
#include <research_interface/robot/service_types.h>

int main() {
  using Move = research_interface::robot::Move;
  const Move::Deviation deviation(10.0, 3.12, 6.28);
  bool reproduced = false;
  try {
    const Move::Request request(Move::ControllerMode::kJointImpedance,
                               Move::MotionGeneratorMode::kJointPosition,
                               deviation, deviation, true, std::nullopt);
  } catch (const std::invalid_argument& error) {
    const std::string actual(error.what());
    reproduced = actual == "libfranka: Maximum velocities must be provided for variable rate.";
    std::cout << "async/nullopt: " << actual << '\n';
  }
  if (!reproduced) return 1;
  const std::vector<double> velocities{2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26};
  const Move::Request async_request(Move::ControllerMode::kJointImpedance,
                                   Move::MotionGeneratorMode::kJointPosition,
                                   deviation, deviation, true, velocities);
  if (!std::equal(velocities.begin(), velocities.end(), async_request.maximum_velocity.begin())) {
    return 2;
  }
  std::cout << "async/FR3 nominal velocities: accepted and preserved:";
  for (const auto value : async_request.maximum_velocity) std::cout << ' ' << value;
  std::cout << '\n';
  const Move::Request fixed_request(Move::ControllerMode::kJointImpedance,
                                   Move::MotionGeneratorMode::kJointPosition,
                                   deviation, deviation, false, std::nullopt);
  std::cout << "fixed-rate/nullopt: accepted\n";
  return 0;
}
