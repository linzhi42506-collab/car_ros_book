#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <cmath>
#include <exception>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "tcp_plan_demo");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  ros::AsyncSpinner spinner(1);
  spinner.start();
  bool measured = false;
  nh.param("/book_arm/tcp_measured", measured, false);
  if (!measured)
  {
    ROS_ERROR("TCP still provisional. Measure and enter the offset before TCP planning.");
    return 1;
  }
  double dz = 0.02;
  pnh.param("dz", dz, 0.02);
  if (!std::isfinite(dz) || std::abs(dz) > 0.05)
  {
    ROS_ERROR("dz must be finite and within +/-0.05 m.");
    return 1;
  }
  try
  {
    moveit::planning_interface::MoveGroupInterface arm("line_arm");
    if (!arm.getCurrentState(5.0))
    {
      ROS_ERROR("No current joint state. Check lesson18 initialization and /joint_states.");
      return 1;
    }
    arm.setPoseReferenceFrame("base_link");
    arm.setEndEffectorLink("tool_tcp");
    arm.setPlanningTime(5.0);
    arm.setMaxVelocityScalingFactor(0.2);
    arm.setMaxAccelerationScalingFactor(0.2);
    arm.setGoalPositionTolerance(0.005);
    arm.setStartStateToCurrentState();
    const geometry_msgs::PoseStamped current = arm.getCurrentPose("tool_tcp");
    // Change position only. Five arm axes cannot satisfy arbitrary six-dimensional poses.
    arm.setPositionTarget(current.pose.position.x, current.pose.position.y,
                          current.pose.position.z + dz, "tool_tcp");
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    const bool ok = (arm.plan(plan) == moveit::planning_interface::MoveItErrorCode::SUCCESS);
    ROS_INFO("TCP position plan: %s. No execute() is called.", ok ? "SUCCESS" : "FAILED");
    return ok ? 0 : 1;
  }
  catch (const std::exception& e)
  {
    ROS_ERROR("TCP planning failed: %s", e.what());
    return 1;
  }
}
