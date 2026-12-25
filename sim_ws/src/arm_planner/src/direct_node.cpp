// direct_node.cpp —— 最简版本：目标点 → 一次逆解 → 关节空间插值 → 发布
//
// 和 planner_node 的区别：
//   planner_node：先到上方点，再沿直线下降，每 3 mm 解一次逆解（20 次 IK）
//   direct_node ：只解一次逆解，五个关节角各自线性走到目标（1 次 IK）
//
// 后者就是工业上说的 MoveJ。路径不是直线，但简单、快、够用。
#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "kinematics.hpp"

using namespace std::chrono_literals;

class DirectNode : public rclcpp::Node
{
public:
  DirectNode() : Node("arm_direct"), model_(arm::Model::leArm5(declare_parameter<double>("tcp_z", 0.115)))
  {
    duration_ = declare_parameter<double>("move_seconds", 1.5);

    joint_names_ = {
      "joint_base_wheel1", "joint_base_wheel2", "joint_base_wheel3", "joint_base_wheel4",
      "joint_base_camera1", "joint_camera1_camera2",
      "joint_sixth_seventh_1_1", "joint_sixth_seventh_2_1",
    };
    const auto names = model_.jointNames();
    joint_names_.insert(joint_names_.end(), names.begin(), names.end());
    position_.assign(joint_names_.size(), 0.0);

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      "/target_marker", rclcpp::QoS(1).transient_local());

    sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/target_point", 10, std::bind(&DirectNode::onTarget, this, std::placeholders::_1));

    timer_ = create_wall_timer(20ms, std::bind(&DirectNode::tick, this));

    RCLCPP_INFO(get_logger(), "arm_direct 就绪（MoveJ：只解一次逆解）");

    const auto auto_target = declare_parameter<std::string>("auto_target", "");
    if (!auto_target.empty())
    {
      std::vector<double> v;
      std::stringstream ss(auto_target);
      std::string item;
      while (std::getline(ss, item, ',')) v.push_back(std::stod(item));
      if (v.size() == 3)
        startMove(Eigen::Vector3d(v[0], v[1], v[2]));
    }
  }

private:
  std::vector<double> currentQ() const
  {
    return std::vector<double>(position_.end() - model_.dof(), position_.end());
  }

  void onTarget(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    startMove(Eigen::Vector3d(msg->point.x, msg->point.y, msg->point.z));
  }

  void startMove(const Eigen::Vector3d& target)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = arm::solvePosition(model_, target, currentQ());
    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0).count();

    publishMarker(target);

    if (!r.ok)
    {
      // 失败要说清楚：差多少、最近能到哪
      RCLCPP_ERROR(get_logger(), "逆解失败（%.1f ms）：差 %.1f mm，最近可达点 (%.3f, %.3f, %.3f)",
                   ms, r.error * 1000.0, r.nearest.x(), r.nearest.y(), r.nearest.z());
      return;
    }

    start_q_ = currentQ();
    target_q_ = r.q;
    elapsed_ = 0.0;
    playing_ = true;
    RCLCPP_INFO(get_logger(), "逆解成功（%.1f ms）：开始关节空间插值，%.1f 秒", ms, duration_);
  }

  void tick()
  {
    if (playing_)
    {
      elapsed_ += 0.02;
      const double s = std::min(1.0, elapsed_ / duration_);
      const std::size_t n = model_.dof();
      for (std::size_t i = 0; i < n; ++i)
        position_[position_.size() - n + i] = start_q_[i] + (target_q_[i] - start_q_[i]) * s;

      if (s >= 1.0)
      {
        playing_ = false;
        const auto p = arm::tcp(model_, target_q_);
        RCLCPP_INFO(get_logger(), "已到达：TCP = (%.3f, %.3f, %.3f)", p.x(), p.y(), p.z());
      }
    }
    publishState();
  }

  void publishState()
  {
    sensor_msgs::msg::JointState msg;
    msg.header.stamp = now();
    msg.name = joint_names_;
    msg.position = position_;
    joint_pub_->publish(msg);
  }

  void publishMarker(const Eigen::Vector3d& p)
  {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "base_link";
    m.header.stamp = now();
    m.ns = "target";
    m.type = visualization_msgs::msg::Marker::SPHERE;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = p.x();
    m.pose.position.y = p.y();
    m.pose.position.z = p.z();
    m.pose.orientation.w = 1.0;
    m.scale.x = m.scale.y = m.scale.z = 0.02;
    m.color.r = 1.0f;
    m.color.a = 0.9f;
    marker_pub_->publish(m);
  }

  arm::Model model_;
  double duration_{1.5};
  std::vector<std::string> joint_names_;
  std::vector<double> position_;
  std::vector<double> start_q_, target_q_;
  double elapsed_{0.0};
  bool playing_{false};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DirectNode>());
  rclcpp::shutdown();
  return 0;
}