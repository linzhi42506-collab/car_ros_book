#include <ros/ros.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "calibration_joint_pose");
  ros::NodeHandle pnh("~");
  ros::AsyncSpinner spinner(1);
  spinner.start();
  std::vector<double> degrees;
  bool execute = false;
  pnh.param("execute", execute, false);
  if (!pnh.getParam("joints_deg", degrees) || degrees.size() != 5)
  {
    ROS_ERROR("Load joints_deg as a ROS array using calibration_joint_pose.launch; C++ command-line array parameters are strings");
    return 1;
  }
  const std::vector<std::string> names{
    "joint_base_second", "joint_second_third", "joint_third_fourth",
    "joint_fourth_fifth", "joint_fifth_sixth"};
  std::map<std::string, double> goal;
  for (std::size_t i = 0; i < names.size(); ++i)
  {
    if (!std::isfinite(degrees[i]) || std::abs(degrees[i]) > 89.0)
    {
      ROS_ERROR("Joint target must be finite and within +/-89 degrees");
      return 1;
    }
    goal[names[i]] = degrees[i] * std::acos(-1.0) / 180.0;
  }
  try
  {
    moveit::planning_interface::MoveGroupInterface arm("line_arm");
    if (!arm.getCurrentState(5.0))
      throw std::runtime_error("No current state; initialize the existing bridge first");
    arm.setStartStateToCurrentState();
    arm.setPlanningTime(5.0);
    arm.setMaxVelocityScalingFactor(0.3);
    arm.setMaxAccelerationScalingFactor(0.3);
    if (!arm.setJointValueTarget(goal))
      throw std::runtime_error("Joint target rejected by the model");
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (arm.plan(plan) != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("Planning failed; no execution requested");
    if (execute && arm.execute(plan) != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("Execution failed; do not take a calibration sample");
    ROS_INFO("%s. Wait for the arm to settle and check marker visibility before sampling.",
             execute ? "Execution completed by the current controller" : "Plan only; pass _execute:=true to execute");
  }
  catch (const std::exception& error)
  {
    ROS_ERROR("%s", error.what());
    return 1;
  }
  return 0;
}
