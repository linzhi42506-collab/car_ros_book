#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>

#include <ros/ros.h>
#include <book_arm_viewer/ArmPoseTarget.h>
#include <book_arm_viewer/ServoTarget.h>

#include "joint_config.hpp"

class ArmPoseNode
{
public:
  ArmPoseNode() : private_nh_("~")
  {
    loadConfigs();
    servo_pub_ = nh_.advertise<book_arm_viewer::ServoTarget>(
      "/book_arm/raw_target", 1, false);
    pose_sub_ = nh_.subscribe(
      "/book_arm/pose_target", 1, &ArmPoseNode::targetCallback, this);
    ROS_INFO("Loaded six factory joint mappings; waiting for /book_arm/pose_target");
  }

private:
  void loadConfigs()
  {
    const std::array<std::string, 6> names = {{
      "gripper", "wrist_roll", "wrist_pitch", "elbow", "shoulder", "base"
    }};

    for (std::size_t i = 0; i < names.size(); ++i) {
      JointConfig config{};
      config.name = names[i];
      const std::string prefix = "joints/" + config.name;

      if (!private_nh_.getParam(prefix + "/id", config.id) ||
          !private_nh_.getParam(prefix + "/reference_position", config.reference_position) ||
          !private_nh_.getParam(prefix + "/direction", config.direction) ||
          !private_nh_.getParam(prefix + "/units_per_degree", config.units_per_degree) ||
          !private_nh_.getParam(prefix + "/min_deg", config.min_deg) ||
          !private_nh_.getParam(prefix + "/max_deg", config.max_deg)) {
        throw std::runtime_error("Missing configuration for " + config.name);
      }

      validateJointConfig(config);
      if (config.id != static_cast<int>(i + 1)) {
        throw std::runtime_error("Factory servo ID mismatch for " + config.name);
      }
      configs_by_id_[i] = config;
      ROS_INFO("%s -> ID %d", config.name.c_str(), config.id);
    }
  }

  void targetCallback(const book_arm_viewer::ArmPoseTargetConstPtr &msg)
  {
    if (msg->duration_ms == 0) {
      ROS_WARN("duration_ms must be greater than zero");
      return;
    }

    
    const std::array<double, 6> angles_by_id = {{
      msg->gripper_deg, msg->wrist_roll_deg, msg->wrist_pitch_deg,
      msg->elbow_deg, msg->shoulder_deg, msg->base_deg
    }};

    book_arm_viewer::ServoTarget output;
    output.duration_ms = msg->duration_ms;
    for (std::size_t i = 0; i < angles_by_id.size(); ++i) {
      try {
        const int position = angleToPosition(configs_by_id_[i], angles_by_id[i]);
        output.positions[i] = static_cast<std::uint16_t>(position);
      } catch (const std::exception &error) {
        ROS_WARN("Rejected complete pose at %s: %s",
                 configs_by_id_[i].name.c_str(), error.what());
        return;
      }
    }

    if (servo_pub_.getNumSubscribers() == 0) {
      ROS_WARN("No ServoTarget subscriber yet; pose was not sent");
      return;
    }
    
    servo_pub_.publish(output);
    ROS_INFO("Published complete pose; duration=%u ms",
             static_cast<unsigned int>(output.duration_ms));
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  std::array<JointConfig, 6> configs_by_id_;
  ros::Publisher servo_pub_;
  ros::Subscriber pose_sub_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_pose_node");
  try {
    ArmPoseNode node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("Pose node failed: %s", error.what());
    return 1;
  }
  return 0;
}
