#include "planner.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void require(bool condition, const char* message)
{
  if (!condition) throw std::runtime_error(message);
}
}

int main() try
{
  const auto model = arm::Model::leArm5();
  const std::vector<double> seed(model.dof(), 0.0);
  const Eigen::Vector3d target(0.40, 0.0, 0.05);
  const auto plan = arm::planGrasp(model, target, seed);
  require(plan.ok && plan.path.size() == 21, "Expected approach and 20 descent steps");

  double max_error = 0.0, max_jump = 0.0;
  for (std::size_t i = 0; i < plan.path.size(); ++i) {
    const auto& q = plan.path[i].q;
    require(q.size() == seed.size(), "Unexpected joint count");
    for (std::size_t j = 0; j < q.size(); ++j) {
      require(std::isfinite(q[j]) && std::abs(q[j]) <= arm::IKOptions{}.joint_limit,
              "Invalid joint position");
      if (i > 0)
        max_jump = std::max(max_jump, std::abs(q[j] - plan.path[i-1].q[j]));
    }
    // Check FK against the requested line, independent of the stored waypoint position.
    const Eigen::Vector3d expected(0.40, 0.0, 0.11 - 0.003 * i);
    const double error = (arm::tcp(model, q) - expected).norm();
    require(std::isfinite(error) && error < 0.001, "TCP outside 1 mm tolerance");
    max_error = std::max(max_error, error);
  }
  require(max_jump <= 0.15 && std::abs(plan.max_jump - max_jump) < 1e-10,
          "Joint discontinuity or inconsistent diagnostics");
  std::cout << "PASS  21 points, max FK residual " << max_error * 1000.0
            << " mm, max joint step " << max_jump << " rad\n";

  const auto far = arm::planGrasp(model, Eigen::Vector3d(0.46, 0.0, 0.058), seed);
  require(!far.ok && far.shortfall_mm > 0.0 && std::isfinite(far.shortfall_mm),
          "Expected failed IK with a finite residual");
  std::cout << "PASS  Failed IK reported " << far.shortfall_mm << " mm residual\n";

  arm::PlanOptions strict;
  strict.max_joint_jump = 0.001;
  const auto blocked = arm::planGrasp(model, target, seed, strict);
  require(!blocked.ok && blocked.max_jump > strict.max_joint_jump,
          "Expected rejection at the tightened joint limit");
  std::cout << "PASS  Rejected excessive joint step\n";
  return 0;
}
catch (const std::exception& e)
{
  std::cerr << "FAIL  " << e.what() << '\n';
  return 1;
}
