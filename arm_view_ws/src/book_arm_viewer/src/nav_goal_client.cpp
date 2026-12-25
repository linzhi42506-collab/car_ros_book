#include <ros/ros.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <tf2/LinearMath/Quaternion.h>
#include <cmath>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "book_nav_goal");
  ros::NodeHandle pnh("~");
  double x, y, yaw, timeout;
  pnh.param("timeout_s", timeout, 90.0);
  if (!pnh.getParam("x", x) || !pnh.getParam("y", y) || !pnh.getParam("yaw_deg", yaw) ||
      !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(timeout) || timeout <= 0)
  {
    ROS_ERROR("Set _x:=... _y:=... _yaw_deg:=... using coordinates in the loaded map"); return 1;
  }
  actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction> client("/move_base", true);
  if (!client.waitForServer(ros::Duration(10))) { ROS_ERROR("move_base unavailable"); return 1; }
  move_base_msgs::MoveBaseGoal goal;
  goal.target_pose.header.frame_id = "map"; goal.target_pose.header.stamp = ros::Time::now();
  goal.target_pose.pose.position.x = x; goal.target_pose.pose.position.y = y;
  tf2::Quaternion q; q.setRPY(0, 0, yaw * std::acos(-1.0) / 180.0);
  goal.target_pose.pose.orientation.x = q.x(); goal.target_pose.pose.orientation.y = q.y();
  goal.target_pose.pose.orientation.z = q.z(); goal.target_pose.pose.orientation.w = q.w();
  client.sendGoal(goal);
  if (!client.waitForResult(ros::Duration(timeout)))
  { client.cancelGoal(); client.waitForResult(ros::Duration(3)); ROS_ERROR("Navigation timed out; goal cancelled"); return 1; }
  if (client.getState() != actionlib::SimpleClientGoalState::SUCCEEDED)
  { ROS_ERROR("Navigation failed: %s", client.getState().toString().c_str()); return 1; }
  ROS_INFO("Navigation goal succeeded; no automatic grasp was requested");
  return 0;
}
