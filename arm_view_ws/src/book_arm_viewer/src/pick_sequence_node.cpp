#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <std_srvs/Trigger.h>
#include <book_arm_viewer/ArmPoseTarget.h>

#include "joint_config.hpp"

struct PickStep
{
  std::string name;
  book_arm_viewer::ArmPoseTarget target;
  double settle_s;
};

class PickSequenceNode
{
public:
  PickSequenceNode() : private_nh_("~"), running_(false), step_index_(0)
  {
    loadSteps();
    pose_pub_ = nh_.advertise<book_arm_viewer::ArmPoseTarget>(
      "/book_arm/pose_target", 1, false);
    start_service_ = nh_.advertiseService(
      "/book_arm/start_pick", &PickSequenceNode::startCallback, this);
    timer_ = nh_.createWallTimer(
      ros::WallDuration(0.02), &PickSequenceNode::timerCallback, this);
    ROS_INFO("Loaded %zu steps; call /book_arm/start_pick to begin", steps_.size());
  }

private:
  void loadSteps()
  {
    // ???angles_deg?ArmPoseTarget????????
    const std::array<std::string, 6> joint_names = {{
      "base", "shoulder", "elbow", "wrist_pitch", "wrist_roll", "gripper"
    }};
    const std::array<int, 6> expected_ids = {{6, 5, 4, 3, 2, 1}};
    std::array<JointConfig, 6> configs;

    for (std::size_t i = 0; i < joint_names.size(); ++i) {
      JointConfig config{};
      config.name = joint_names[i];
      const std::string prefix = "joints/" + config.name;
      if (!private_nh_.getParam(prefix + "/id", config.id) ||
          !private_nh_.getParam(prefix + "/reference_position", config.reference_position) ||
          !private_nh_.getParam(prefix + "/direction", config.direction) ||
          !private_nh_.getParam(prefix + "/units_per_degree", config.units_per_degree) ||
          !private_nh_.getParam(prefix + "/min_deg", config.min_deg) ||
          !private_nh_.getParam(prefix + "/max_deg", config.max_deg)) {
        throw std::runtime_error("Missing joint configuration: " + config.name);
      }
      validateJointConfig(config);//??
      if (config.id != expected_ids[i]) {
        throw std::runtime_error("Factory ID mismatch: " + config.name);
      }
      configs[i] = config;
    }
//??????????????????????????????????????
    std::vector<std::string> names;
    if (!private_nh_.getParam("step_names", names) || names.empty()) {
      throw std::runtime_error("step_names must be a nonempty list");
    }
//????**???????**??????????
    for (const std::string &name : names) {
      const std::string prefix = "steps/" + name;
      std::vector<double> angles;
      int duration_ms;
      double settle_s;
      if (!private_nh_.getParam(prefix + "/angles_deg", angles) ||
          !private_nh_.getParam(prefix + "/duration_ms", duration_ms) ||
          !private_nh_.getParam(prefix + "/settle_s", settle_s)) {
        throw std::runtime_error("Missing step configuration: " + name);
      }
      if (angles.size() != 6 || duration_ms < 1 || duration_ms > 65535 ||
          !std::isfinite(settle_s) || settle_s < 0.0 || settle_s > 60.0) {
        throw std::runtime_error("Invalid step fields: " + name);
      }

      // ????????????????????????????
      for (std::size_t i = 0; i < angles.size(); ++i) {
        try {
          angleToPosition(configs[i], angles[i]);
        } catch (const std::exception &error) {
          throw std::runtime_error(name + "/" + joint_names[i] + ": " + error.what());
        }
      }

      PickStep step;
      step.name = name;
      step.target.base_deg = angles[0];
      step.target.shoulder_deg = angles[1];
      step.target.elbow_deg = angles[2];
      step.target.wrist_pitch_deg = angles[3];
      step.target.wrist_roll_deg = angles[4];
      step.target.gripper_deg = angles[5];
      step.target.duration_ms = static_cast<std::uint16_t>(duration_ms);
      step.settle_s = settle_s;
      steps_.push_back(step);
    }
  }
//?? ?????? ????????????????
  bool startCallback(std_srvs::Trigger::Request &,
                     std_srvs::Trigger::Response &response)
  {
    if (running_) {
      response.success = false;
      response.message = "Sequence is already running";
      return true;
    }
    if (pose_pub_.getNumSubscribers() == 0) {
      response.success = false;
      response.message = "No pose subscriber; start arm_pose.launch first";
      return true;
    }

    step_index_ = 0;
    running_ = true;
    publishCurrentStep();
    response.success = true;
    response.message = "Sequence started; this is not grasp feedback";
    return true;
  }

  void publishCurrentStep()
  {
    const PickStep &step = steps_[step_index_];//`step_index_`????????????
    pose_pub_.publish(step.target);
    const double wait_s = step.target.duration_ms / 1000.0 + step.settle_s;//???????????????????
    next_time_ = ros::WallTime::now() + ros::WallDuration(wait_s);//?????????**?????????**??????? `next_time_
    ROS_INFO("Step %zu/%zu: %s; waiting %.2f seconds",               
             step_index_ + 1, steps_.size(), step.name.c_str(), wait_s);
  }

  void timerCallback(const ros::WallTimerEvent &)
  {
    if (!running_ || ros::WallTime::now() < next_time_) {//????????????
      return;
    }

    ++step_index_;
    if (step_index_ >= steps_.size()) {//???????????????
      running_ = false;
      ROS_INFO("Command sequence finished by schedule; grasp success is not measured");
      return;
    }
    if (pose_pub_.getNumSubscribers() == 0) {//??????????? `arm_pose_node` ??????????
      running_ = false;
      ROS_ERROR("Pose subscriber disconnected; no further steps will be sent");
      return;
    }
    publishCurrentStep();
  }
//**??????????????**?
  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  ros::Publisher pose_pub_;
  ros::ServiceServer start_service_;
  ros::WallTimer timer_;
  std::vector<PickStep> steps_;
  bool running_;
  std::size_t step_index_;
  ros::WallTime next_time_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "pick_sequence_node");
  try {
    PickSequenceNode node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("Sequence node failed: %s", error.what());
    return 1;
  }
  return 0;
}
