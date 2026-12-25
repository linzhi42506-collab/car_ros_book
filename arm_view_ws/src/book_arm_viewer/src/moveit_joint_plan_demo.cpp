#include <array>
#include <cmath>
#include <exception>
#include <map>
#include <memory>
#include <string>

#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/MoveItErrorCodes.h>
#include <trajectory_msgs/JointTrajectory.h>

class MoveItJointPlanDemo
{
public:
  MoveItJointPlanDemo()
  : private_nh_("~"),
    move_group_("line_arm",std::shared_ptr<tf2_ros::Buffer>(),
                     ros::WallDuration(20,0)),
    execute_(false)
   {
     private_nh_.param<bool>("execute",execute_,false);
   }
     
   bool run()
   {
     if(! loadTarget()) {
       return false;
       }
       
       move_group_.startStateMonitor(5.0);
       moveit::core::RobotStatePtr state = move_group_.getCurrentState(5.0);
       if(! state) {
         ROS_ERROR("No current atate.Check /joint_atates and the ROS master.");
         return false;
         }
         
         
     if (!state->satisfiesBounds()) {
      ROS_ERROR("Current model state is outside joint bounds.");
      return false;
    }

    ROS_INFO("Planning frame: %s", move_group_.getPlanningFrame().c_str());
    ROS_INFO("Arm group: line_arm; wrist link: sixth");
    move_group_.setStartState(*state);
    move_group_.setPlannerId("RRTConnect");
    move_group_.setPlanningTime(5.0);
    move_group_.setNumPlanningAttempts(3);//????3?
    move_group_.setGoalJointTolerance(0.005);//??????
    move_group_.setMaxVelocityScalingFactor(0.5);//?????????
    move_group_.setMaxAccelerationScalingFactor(0.5);

    if (!move_group_.setJointValueTarget(target_)) {//?????????
      ROS_ERROR("Target rejected. Check joint names and radian limits.");
      return false;
    }

    moveit::planning_interface::MoveGroupInterface::Plan plan;//????`plan`?????????**?????????
    const moveit::core::MoveItErrorCode result = move_group_.plan(plan);
    if (result.val != moveit_msgs::MoveItErrorCodes::SUCCESS) {//????????
      ROS_ERROR("Planning failed: code=%d", result.val);
      return false;
    }
//**???????????????**
    const trajectory_msgs::JointTrajectory &trajectory =
      plan.trajectory_.joint_trajectory;
    if (trajectory.points.empty()) {
      ROS_ERROR("Planning returned an empty trajectory.");
      return false;
    }
    ROS_INFO("Planning succeeded: %zu points, duration %.3f s",
             trajectory.points.size(),
             trajectory.points.back().time_from_start.toSec());
//????????
    if (!execute_) {
      ROS_INFO("Plan only. Fake state has not been moved by this client.");
      return true;
    }
//???????????????????
    std::string manager;
    if (!private_nh_.getParam("/move_group/moveit_controller_manager", manager) ||
        manager != "moveit_fake_controller_manager/MoveItFakeControllerManager") {
      ROS_ERROR("This lesson executes only with the configured fake manager.");
      return false;
    }

    const moveit::core::MoveItErrorCode executed = move_group_.execute(plan);
    if (executed.val != moveit_msgs::MoveItErrorCodes::SUCCESS) {
      ROS_ERROR("Fake execution failed: code=%d", executed.val);
      return false;
    }
    ROS_INFO("Fake execution succeeded.");
    return true;
  }

private:
  bool loadTarget()
  {
    const std::array<std::string, 5> names = {{
      "joint_base_second",
      "joint_second_third",
      "joint_third_fourth",
      "joint_fourth_fifth",
      "joint_fifth_sixth"
    }};

    for (const std::string &name : names) {
      double value = 0.0;
      if (!private_nh_.getParam("target/" + name, value) ||
          !std::isfinite(value)) {
        ROS_ERROR("Missing or invalid target: %s", name.c_str());
        return false;
      }
      target_[name] = value;
    }
    return true;
  }

  ros::NodeHandle private_nh_;
  moveit::planning_interface::MoveGroupInterface move_group_;
  std::map<std::string, double> target_;
  bool execute_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "moveit_joint_plan_demo");
  ros::AsyncSpinner spinner(1);
  spinner.start();

  try {
    MoveItJointPlanDemo node;
    return node.run() ? 0 : 1;
  } catch (const std::exception &error) {
    ROS_FATAL("MoveIt client error: %s", error.what());
    return 1;
  }
}
