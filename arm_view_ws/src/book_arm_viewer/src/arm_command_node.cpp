// 第07课：ROS1 命令驱动的模型节点。
// 这个节点只发布 /joint_states，不打开串口，也不会控制真实机械臂。

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>

#include <book_arm_viewer/ArmTarget.h>

class ArmCommandNode
{
public:
  ArmCommandNode()
  {
    arm_names_ = {{
      "joint_base_second",
      "joint_second_third",
      "joint_third_fourth",
      "joint_fourth_fifth",
      "joint_fifth_sixth"
    }};

    for (const std::string &name : arm_names_) {
      positions_[name] = 0.0;
      lower_[name] = -1.57;
      upper_[name] = 1.57;
    }

    const std::vector<std::string> other_names = {
      "joint_base_camera1", "joint_camera1_camera2",
      "joint_sixth_seventh_1_1", "joint_sixth_seventh_2_1",
      "joint_base_wheel1", "joint_base_wheel2",
      "joint_base_wheel3", "joint_base_wheel4"
    };
    for (const std::string &name : other_names) {
      positions_[name] = 0.0;
    }

    state_publisher_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 1);
    target_subscriber_ = nh_.subscribe(
      "/book_arm/target", 10, &ArmCommandNode::targetCallback, this);
    update_timer_ = nh_.createTimer(
      ros::Duration(0.05), &ArmCommandNode::updateCallback, this);

    ROS_INFO("命令模式已启动，等待 /book_arm/target");
  }

  void publishState()
  {
    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now();
    for (const auto &item : positions_) {
      msg.name.push_back(item.first);
      msg.position.push_back(item.second);
    }
    state_publisher_.publish(msg);
  }

private:
  void targetCallback(const book_arm_viewer::ArmTargetConstPtr &msg)
  {
    const std::array<double, 5> degrees = {{
      msg->base_deg, msg->shoulder_deg, msg->elbow_deg,
      msg->wrist_pitch_deg, msg->wrist_roll_deg
    }};

    if (!std::isfinite(msg->duration) || msg->duration <= 0.0) {
      ROS_WARN("忽略目标：duration 必须是正数");
      return;
    }

    const double pi = 3.14159265358979323846;
    std::array<double, 5> targets{};
    for (std::size_t i = 0; i < arm_names_.size(); ++i) {
      targets[i] = degrees[i] * pi / 180.0;
      if (!std::isfinite(targets[i]) ||
          targets[i] < lower_[arm_names_[i]] ||
          targets[i] > upper_[arm_names_[i]]) {
        ROS_WARN("忽略目标：%s 超出模型限位", arm_names_[i].c_str());
        return;
      }
    }

    for (std::size_t i = 0; i < arm_names_.size(); ++i) {
      start_positions_[i] = positions_[arm_names_[i]];
      target_positions_[i] = targets[i];
    }
    motion_duration_ = msg->duration;
    motion_start_ = ros::WallTime::now();
    moving_ = true;

    ROS_INFO("收到目标：[%.1f, %.1f, %.1f, %.1f, %.1f] 度，持续 %.1f 秒",
      degrees[0], degrees[1], degrees[2], degrees[3], degrees[4], motion_duration_);
  }

  void updateCallback(const ros::TimerEvent &)
  {
    if (moving_) {
      const double elapsed = (ros::WallTime::now() - motion_start_).toSec();
      const double fraction = std::min(elapsed / motion_duration_, 1.0);
      for (std::size_t i = 0; i < arm_names_.size(); ++i) {
        positions_[arm_names_[i]] =
          start_positions_[i] + fraction * (target_positions_[i] - start_positions_[i]);
      }
      if (fraction >= 1.0) {
        moving_ = false;
        ROS_INFO("模型已到达目标");
      }
    }
    publishState();
  }

  ros::NodeHandle nh_;
  ros::Publisher state_publisher_;
  ros::Subscriber target_subscriber_;
  ros::Timer update_timer_;
  std::array<std::string, 5> arm_names_;
  std::map<std::string, double> positions_;
  std::map<std::string, double> lower_;
  std::map<std::string, double> upper_;
  std::array<double, 5> start_positions_{{0, 0, 0, 0, 0}};
  std::array<double, 5> target_positions_{{0, 0, 0, 0, 0}};
  ros::WallTime motion_start_;
  double motion_duration_{1.0};
  bool moving_{false};
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_command_node");
  ArmCommandNode node;
  ros::spin();
  return 0;
}
