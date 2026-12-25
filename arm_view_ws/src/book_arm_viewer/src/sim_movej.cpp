// 第二课：用 C++ 的 movej() 操作 RViz 模型。
// 本文件只发布 /joint_states，不打开串口，也不会控制真实机械臂。

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/JointState.h>

class SimArm
{
public:
  SimArm()
  {
    // 这里的顺序必须与 URDF 中的关节名保持一致。
    arm_names_ = {{
      "joint_base_second",
      "joint_second_third",
      "joint_third_fourth",
      "joint_fourth_fifth",
      "joint_fifth_sixth"
    }};

    // 这是模型中的弧度限位；真实舵机限位要开机后单独核对。
    for (const std::string &name : arm_names_) {
      positions_[name] = 0.0;
      lower_[name] = -1.57;
      upper_[name] = 1.57;
    }

    // 保留 URDF 中其它可动关节，避免车体或夹爪的 TF 消失。
    const std::vector<std::string> other_names = {
      "joint_base_camera1", "joint_camera1_camera2",
      "joint_sixth_seventh_1_1", "joint_sixth_seventh_2_1",
      "joint_base_wheel1", "joint_base_wheel2",
      "joint_base_wheel3", "joint_base_wheel4"
    };
    for (const std::string &name : other_names) {
      positions_[name] = 0.0;
    }

    publisher_ = nh_.advertise<sensor_msgs::JointState>("/joint_states", 1);
  }

  void publish()
  {
    sensor_msgs::JointState msg;
    msg.header.stamp = ros::Time::now();
    for (const auto &item : positions_) {
      msg.name.push_back(item.first);
      msg.position.push_back(item.second);
    }
    publisher_.publish(msg);
  }

  void hold(const double seconds)
  {
    const ros::WallTime start = ros::WallTime::now();
    while (ros::ok() && (ros::WallTime::now() - start).toSec() < seconds) {
      publish();
      ros::spinOnce();
      rate_.sleep();
    }
  }

  // 模型专用 movej：角度用度，duration 用秒，内部转换为 ROS 使用的弧度。
  void movej(const std::array<double, 5> &degrees, const double duration)
  {
    if (duration <= 0.0 || !std::isfinite(duration)) {
      throw std::invalid_argument("duration 必须是正数");
    }

    std::array<double, 5> targets{};
    for (std::size_t i = 0; i < arm_names_.size(); ++i) {
      constexpr double pi = 3.14159265358979323846;
      targets[i] = degrees[i] * pi / 180.0;
      if (!std::isfinite(targets[i]) ||
          targets[i] < lower_[arm_names_[i]] ||
          targets[i] > upper_[arm_names_[i]]) {
        throw std::invalid_argument("目标角度超出模型限位: " + arm_names_[i]);
      }
    }

    std::array<double, 5> starts{};
    for (std::size_t i = 0; i < arm_names_.size(); ++i) {
      starts[i] = positions_[arm_names_[i]];
    }

    ROS_INFO("仅模型 movej: [%.1f, %.1f, %.1f, %.1f, %.1f] 度，持续 %.1f 秒",
             degrees[0], degrees[1], degrees[2], degrees[3], degrees[4], duration);

    const ros::WallTime start_time = ros::WallTime::now();
    while (ros::ok()) {
      const double elapsed = (ros::WallTime::now() - start_time).toSec();
      const double fraction = std::min(elapsed / duration, 1.0);
      for (std::size_t i = 0; i < arm_names_.size(); ++i) {
        positions_[arm_names_[i]] = starts[i] + fraction * (targets[i] - starts[i]);
      }
      publish();
      ros::spinOnce();
      if (fraction >= 1.0) {
        return;
      }
      rate_.sleep();
    }
  }

private:
  ros::NodeHandle nh_;
  ros::Publisher publisher_;
  ros::WallRate rate_{20.0};
  std::array<std::string, 5> arm_names_;
  std::map<std::string, double> positions_;
  std::map<std::string, double> lower_;
  std::map<std::string, double> upper_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "book_sim_movej");
  try {
    SimArm arm;
    ROS_INFO("C++ 模型模式：只发布 /joint_states，不控制实物");
    arm.hold(3.0);
    arm.movej({{20.0, 0.0, 0.0, 0.0, 0.0}}, 4.0);
    arm.hold(2.0);
    arm.movej({{0.0, 0.0, 0.0, 0.0, 0.0}}, 4.0);
    ROS_INFO("C++ 演示结束，保持当前姿态；按 Ctrl+C 退出");
    while (ros::ok()) {
      arm.publish();
      ros::spinOnce();
      ros::WallDuration(0.05).sleep();
    }
  } catch (const std::exception &error) {
    ROS_FATAL("模型 movej 失败: %s", error.what());
    return 1;
  }
  return 0;
}
