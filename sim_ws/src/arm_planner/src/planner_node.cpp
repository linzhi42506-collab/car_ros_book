// planner_node.cpp —— 收到一个目标点，自己算 IK 和下降路径，然后在 RViz2 里动给你看
//
// 输入: /target_point   (geometry_msgs/PointStamped，frame_id = base_link)
// 输出: /joint_states   (sensor_msgs/JointState)
//       /target_marker  (visualization_msgs/Marker，目标球 + 末端路径线)
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "planner.hpp"

using namespace std::chrono_literals;

namespace {

std::vector<double> parseCsv(const std::string& text, std::size_t expected)
{
  std::vector<double> out;
  std::stringstream ss(text);
  std::string item;
  while (std::getline(ss, item, ',')) out.push_back(std::stod(item));
  if (out.size() != expected) out.clear();
  return out;
}

}  // namespace

class PlannerNode : public rclcpp::Node
{
public:
  PlannerNode()
  : Node("arm_planner"),
    model_(arm::Model::leArm5(declare_parameter<double>("tcp_z", 0.115)))
  {
    approach_ = declare_parameter<double>("approach", 0.06);
    step_ = declare_parameter<double>("step", 0.003);
    hold_ = declare_parameter<double>("hold_seconds", 1.0);

    // 关节表：13 个可动关节，除机械臂外都保持 0
    joint_names_ = {
      "joint_base_wheel1", "joint_base_wheel2", "joint_base_wheel3", "joint_base_wheel4",
      "joint_base_camera1", "joint_camera1_camera2",
      "joint_sixth_seventh_1_1", "joint_sixth_seventh_2_1",
    };
    const auto arm_names = model_.jointNames();
    joint_names_.insert(joint_names_.end(), arm_names.begin(), arm_names.end());
    position_.assign(joint_names_.size(), 0.0);

    auto joint_qos = rclcpp::QoS(10);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", joint_qos);

    auto latched = rclcpp::QoS(1).transient_local();
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/target_marker", latched);

    sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/target_point", 10,
      std::bind(&PlannerNode::onTarget, this, std::placeholders::_1));

    timer_ = create_wall_timer(20ms, std::bind(&PlannerNode::tick, this));

    RCLCPP_INFO(get_logger(), "arm_planner 就绪：往 /target_point 发 PointStamped 即可");
    RCLCPP_INFO(get_logger(), "  例: ros2 topic pub --once /target_point geometry_msgs/msg/PointStamped "
                              "\"{header: {frame_id: base_link}, point: {x: 0.40, y: 0.0, z: 0.05}}\"");

    // 可选：启动就自动跑一个目标，方便一眼看到效果
    const auto auto_target = declare_parameter<std::string>("auto_target", "");
    if (!auto_target.empty())
    {
      const auto v = parseCsv(auto_target, 3);
      if (!v.empty())
      {
        RCLCPP_INFO(get_logger(), "auto_target = [%.3f %.3f %.3f]", v[0], v[1], v[2]);
        planAndPlay(Eigen::Vector3d(v[0], v[1], v[2]));
      }
    }
  }

private:
  void onTarget(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    if (!msg->header.frame_id.empty() && msg->header.frame_id != "base_link")
    {
      RCLCPP_WARN(get_logger(), "目标点在 %s 坐标系，本节点只接受 base_link（先自己做 TF 变换）",
                  msg->header.frame_id.c_str());
      return;
    }
    const Eigen::Vector3d p(msg->point.x, msg->point.y, msg->point.z);
    planAndPlay(p);
  }

  void planAndPlay(const Eigen::Vector3d& target)
  {
    target_ = target;
    arm::PlanOptions opt;
    opt.approach = approach_;
    opt.step = step_;

    const auto t0 = std::chrono::steady_clock::now();
    const auto result = arm::planGrasp(model_, target, currentQ(), opt);
    const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0).count();

    publishMarker(target, result.ok ? result.path : std::vector<arm::Waypoint>());

    if (!result.ok)
    {
      RCLCPP_ERROR(get_logger(), "规划失败（%.1f ms）: %s", ms, result.reason.c_str());
      if (result.shortfall_mm > 0)
        RCLCPP_ERROR(get_logger(), "  最近可达点 (%.3f, %.3f, %.3f)，还差 %.1f mm",
                     result.nearest.x(), result.nearest.y(), result.nearest.z(), result.shortfall_mm);
      return;
    }

    path_ = result.path;
    index_ = 0;
    playing_ = true;
    RCLCPP_INFO(get_logger(), "规划成功（%.1f ms）: %zu 个点，最大关节变化 %.3f rad",
                ms, path_.size(), result.max_jump);
  }

  std::vector<double> currentQ() const
  {
    const std::size_t n = model_.dof();
    return std::vector<double>(position_.end() - n, position_.end());
  }

  void tick()
  {
    if (playing_ && index_ < path_.size())
    {
      const auto& q = path_[index_].q;
      if (q.size() == model_.dof())
        std::copy(q.begin(), q.end(), position_.end() - model_.dof());
      ++index_;
      if (index_ >= path_.size())
      {
        playing_ = false;
        RCLCPP_INFO(get_logger(), "已到目标：TCP = (%.3f, %.3f, %.3f)",
                    path_.back().p.x(), path_.back().p.y(), path_.back().p.z());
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

  void publishMarker(const Eigen::Vector3d& target, const std::vector<arm::Waypoint>& path)
  {
    visualization_msgs::msg::Marker ball;
    ball.header.frame_id = "base_link";
    ball.header.stamp = now();
    ball.ns = "target";
    ball.id = 0;
    ball.type = visualization_msgs::msg::Marker::SPHERE;
    ball.action = visualization_msgs::msg::Marker::ADD;
    ball.pose.position.x = target.x();
    ball.pose.position.y = target.y();
    ball.pose.position.z = target.z();
    ball.pose.orientation.w = 1.0;
    ball.scale.x = ball.scale.y = ball.scale.z = 0.02;
    ball.color.r = 1.0f;
    ball.color.g = 0.1f;
    ball.color.b = 0.1f;
    ball.color.a = 0.9f;
    marker_pub_->publish(ball);

    visualization_msgs::msg::Marker line;
    line.header = ball.header;
    line.ns = "path";
    line.id = 1;
    line.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line.action = visualization_msgs::msg::Marker::ADD;
    line.pose.orientation.w = 1.0;
    line.scale.x = 0.004;
    line.color.g = 1.0f;
    line.color.b = 0.3f;
    line.color.a = 0.9f;
    for (const auto& w : path)
    {
      geometry_msgs::msg::Point p;
      p.x = w.p.x();
      p.y = w.p.y();
      p.z = w.p.z();
      line.points.push_back(p);
    }
    marker_pub_->publish(line);
  }

  arm::Model model_;
  double approach_{0.06}, step_{0.003}, hold_{1.0};
  std::vector<std::string> joint_names_;
  std::vector<double> position_;
  std::vector<arm::Waypoint> path_;
  std::size_t index_{0};
  bool playing_{false};
  Eigen::Vector3d target_{Eigen::Vector3d::Zero()};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}