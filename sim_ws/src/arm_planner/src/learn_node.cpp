// learn_node.cpp —— 用【你自己写的】 learn:: 逆解驱动仿真里的机械臂
//
// 数据流：/target_point → learn::solveIKEx() → 关节空间插值 → /joint_states → RViz2
#include <algorithm>
#include <chrono>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "learn_core.hpp"

using namespace std::chrono_literals;

class LearnNode : public rclcpp::Node
{
public:
  LearnNode() : Node("arm_learn")
  {
    duration_ = declare_parameter<double>("move_seconds", 1.5);
    chain_ = learn::chain();

    joint_names_ = {
      "joint_base_wheel1", "joint_base_wheel2", "joint_base_wheel3", "joint_base_wheel4",
      "joint_base_camera1", "joint_camera1_camera2",
      "joint_sixth_seventh_1_1", "joint_sixth_seventh_2_1",
      "joint_base_second", "joint_second_third", "joint_third_fourth",
      "joint_fourth_fifth", "joint_fifth_sixth",
    };
    position_.assign(joint_names_.size(), 0.0);

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      "/target_marker", rclcpp::QoS(1).transient_local());

    sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/target_point", 10, std::bind(&LearnNode::onTarget, this, std::placeholders::_1));
    timer_ = create_wall_timer(20ms, std::bind(&LearnNode::tick, this));

    RCLCPP_INFO(get_logger(), "arm_learn 就绪：用的是你自己写的 learn::solveIKEx()");

    const auto auto_target = declare_parameter<std::string>("auto_target", "");
    if (!auto_target.empty())
    {
      std::vector<double> v;
      std::stringstream ss(auto_target);
      std::string item;
      while (std::getline(ss, item, ',')) v.push_back(std::stod(item));
      if (v.size() == 3) startMove(Eigen::Vector3d(v[0], v[1], v[2]));
    }
  }

private:
  std::vector<double> currentQ() const
  {
    return std::vector<double>(position_.end() - 5, position_.end());
  }

  void onTarget(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    startMove(Eigen::Vector3d(msg->point.x, msg->point.y, msg->point.z));
  }

  void startMove(const Eigen::Vector3d& target)
  {
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = learn::solveIKEx(chain_, target, currentQ());
    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0).count();

    publishMarker(target);

    if (!r.ok)
    {
      RCLCPP_ERROR(get_logger(), "逆解失败（%.1f ms）：迭代 %d 次，差 %.2f mm",
                   ms, r.iterations, r.error * 1000.0);
      return;
    }

    start_q_ = currentQ();
    target_q_ = r.q;
    elapsed_ = 0.0;
    playing_ = true;
    RCLCPP_INFO(get_logger(), "逆解成功（%.1f ms，%d 次迭代）：开始插值",
                ms, r.iterations);
  }

  void tick()
  {
    if (playing_)
    {
      elapsed_ += 0.02;
      const double s = std::min(1.0, elapsed_ / duration_);
      for (std::size_t i = 0; i < 5; ++i)
        position_[position_.size() - 5 + i] = start_q_[i] + (target_q_[i] - start_q_[i]) * s;

      if (s >= 1.0)
      {
        playing_ = false;
        const auto p = learn::tcp(chain_, target_q_);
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

  std::vector<learn::Link> chain_;
  double duration_{1.5};
  std::vector<std::string> joint_names_;
  std::vector<double> position_, start_q_, target_q_;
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
  rclcpp::spin(std::make_shared<LearnNode>());
  rclcpp::shutdown();
  return 0;
}
