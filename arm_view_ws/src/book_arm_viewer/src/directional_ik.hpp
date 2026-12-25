#pragma once
#include <moveit/robot_state/robot_state.h>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <limits>

// Five task constraints: position (3) and tool +Z direction (2). Axial yaw is free.
inline bool downwardIK(moveit::core::RobotState& result,
                       const moveit::core::JointModelGroup* group,
                       const Eigen::Vector3d& target, int attempts = 24)
{
  const auto model = result.getRobotModel();
  const auto* link = model->getLinkModel("tool_tcp");
  if (!link || group->getVariableCount() != 5 || !target.allFinite()) return false;
  const Eigen::Vector3d desired(0, 0, -1);
  const moveit::core::RobotState seed(result);
  for (int attempt = 0; attempt < attempts; ++attempt)
  {
    result = seed;
    if (attempt) result.setToRandomPositions(group);
    for (int iteration = 0; iteration < 100; ++iteration)
    {
      result.update();
      const Eigen::Isometry3d& transform = result.getGlobalLinkTransform(link);
      const Eigen::Vector3d axis = transform.linear().col(2);
      const Eigen::Vector3d position_error = target - transform.translation();
      const Eigen::AngleAxisd rotation(Eigen::Quaterniond::FromTwoVectors(axis, desired));
      if (position_error.norm() < 0.001 && std::abs(rotation.angle()) < 0.08)
        return result.satisfiesBounds(group, 0.0);
      Eigen::MatrixXd jacobian;
      if (!result.getJacobian(group, link, Eigen::Vector3d::Zero(), jacobian)) return false;
      const Eigen::Matrix3d projector = Eigen::Matrix3d::Identity() - axis * axis.transpose();
      jacobian.bottomRows(3) = (0.1 * projector * jacobian.bottomRows(3)).eval();
      Eigen::Matrix<double, 6, 1> error;
      error.head<3>() = position_error;
      error.tail<3>() = 0.1 * rotation.angle() * rotation.axis();
      const Eigen::Matrix<double, 6, 6> regularized =
          jacobian * jacobian.transpose() + 0.000025 * Eigen::Matrix<double, 6, 6>::Identity();
      Eigen::VectorXd step = jacobian.transpose() * regularized.ldlt().solve(error);
      if (!step.allFinite()) break;
      if (step.cwiseAbs().maxCoeff() > 0.15) step *= 0.15 / step.cwiseAbs().maxCoeff();
      std::vector<double> joints;
      result.copyJointGroupPositions(group, joints);
      const auto& names = group->getVariableNames();
      for (std::size_t j = 0; j < joints.size(); ++j)
      {
        const auto& bounds = model->getVariableBounds(names[j]);
        const double low = std::max(bounds.min_position_, -89.0 * std::acos(-1.0) / 180.0);
        const double high = std::min(bounds.max_position_, 89.0 * std::acos(-1.0) / 180.0);
        joints[j] = std::max(low, std::min(high, joints[j] + step[j]));
      }
      result.setJointGroupPositions(group, joints);
    }
  }
  result = seed;
  return false;
}

// Position-only IK for a five-axis arm. Orientation is allowed to follow the
// seed state; callers still validate joint limits, collisions, and continuity.
// This is useful when the physical gripper can reach a point but cannot keep a
// strict vertical tool axis throughout the approach.
inline bool positionIK(moveit::core::RobotState& result,
                       const moveit::core::JointModelGroup* group,
                       const Eigen::Vector3d& target, int attempts = 24)
{
  const auto model = result.getRobotModel();
  const auto* link = model->getLinkModel("tool_tcp");
  if (!link || group->getVariableCount() != 5 || !target.allFinite()) return false;
  const moveit::core::RobotState seed(result);
  for (int attempt = 0; attempt < attempts; ++attempt)
  {
    result = seed;
    if (attempt) result.setToRandomPositions(group);
    for (int iteration = 0; iteration < 150; ++iteration)
    {
      result.update();
      const Eigen::Isometry3d& transform = result.getGlobalLinkTransform(link);
      const Eigen::Vector3d error = target - transform.translation();
      if (error.norm() < 0.001 && result.satisfiesBounds(group, 0.0)) return true;

      Eigen::MatrixXd jacobian;
      if (!result.getJacobian(group, link, Eigen::Vector3d::Zero(), jacobian)) return false;
      const Eigen::MatrixXd position_jacobian = jacobian.topRows(3);
      const Eigen::Matrix3d regularized =
          position_jacobian * position_jacobian.transpose() +
          0.000025 * Eigen::Matrix3d::Identity();
      Eigen::VectorXd step = position_jacobian.transpose() *
          regularized.ldlt().solve(error);
      if (!step.allFinite()) break;
      if (step.cwiseAbs().maxCoeff() > 0.15)
        step *= 0.15 / step.cwiseAbs().maxCoeff();

      std::vector<double> joints;
      result.copyJointGroupPositions(group, joints);
      const auto& names = group->getVariableNames();
      for (std::size_t j = 0; j < joints.size(); ++j)
      {
        const auto& bounds = model->getVariableBounds(names[j]);
        const double low = std::max(bounds.min_position_,
          -89.0 * std::acos(-1.0) / 180.0);
        const double high = std::min(bounds.max_position_,
          89.0 * std::acos(-1.0) / 180.0);
        joints[j] = std::max(low, std::min(high, joints[j] + step[j]));
      }
      result.setJointGroupPositions(group, joints);
    }
  }
  result = seed;
  return false;
}

// Same solver as positionIK, but when the target cannot be reached it also
// reports the closest reachable TCP point. That turns "IK failed" into a
// measurable gap ("14 mm short, mostly toward the arm"), which is the
// difference between a dead end and an actionable instruction.
// Returns true when solved (position error < 1 mm and joints inside bounds).
// Otherwise residual = distance target -> nearest reachable point, and
// nearest = that point, both in the planning frame.
inline bool positionIKReport(moveit::core::RobotState& result,
                             const moveit::core::JointModelGroup* group,
                             const Eigen::Vector3d& target,
                             double& residual, Eigen::Vector3d& nearest,
                             int attempts = 24)
{
  residual = std::numeric_limits<double>::infinity();
  nearest = target;
  const auto model = result.getRobotModel();
  const auto* link = model->getLinkModel("tool_tcp");
  if (!link || group->getVariableCount() != 5 || !target.allFinite()) return false;
  const moveit::core::RobotState seed(result);
  for (int attempt = 0; attempt < attempts; ++attempt)
  {
    result = seed;
    if (attempt) result.setToRandomPositions(group);
    for (int iteration = 0; iteration < 150; ++iteration)
    {
      result.update();
      const Eigen::Isometry3d& transform = result.getGlobalLinkTransform(link);
      const Eigen::Vector3d error = target - transform.translation();
      const double distance = error.norm();
      if (distance < residual)
      {
        residual = distance;
        nearest = transform.translation();
      }
      if (distance < 0.001 && result.satisfiesBounds(group, 0.0)) return true;

      Eigen::MatrixXd jacobian;
      if (!result.getJacobian(group, link, Eigen::Vector3d::Zero(), jacobian)) break;
      const Eigen::MatrixXd position_jacobian = jacobian.topRows(3);
      const Eigen::Matrix3d regularized =
          position_jacobian * position_jacobian.transpose() +
          0.000025 * Eigen::Matrix3d::Identity();
      Eigen::VectorXd step = position_jacobian.transpose() *
          regularized.ldlt().solve(error);
      if (!step.allFinite()) break;
      if (step.cwiseAbs().maxCoeff() > 0.15)
        step *= 0.15 / step.cwiseAbs().maxCoeff();

      std::vector<double> joints;
      result.copyJointGroupPositions(group, joints);
      const auto& names = group->getVariableNames();
      for (std::size_t j = 0; j < joints.size(); ++j)
      {
        const auto& bounds = model->getVariableBounds(names[j]);
        const double low = std::max(bounds.min_position_,
          -89.0 * std::acos(-1.0) / 180.0);
        const double high = std::min(bounds.max_position_,
          89.0 * std::acos(-1.0) / 180.0);
        joints[j] = std::max(low, std::min(high, joints[j] + step[j]));
      }
      result.setJointGroupPositions(group, joints);
    }
  }
  result = seed;
  return false;
}
