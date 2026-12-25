#include <cstdint>
#include <exception>
#include <stdexcept>

#include <ros/ros.h>
#include <book_arm_viewer/JointAngleTarget.h>
#include <book_arm_viewer/ServoMove.h>

#include "joint_config.hpp"


class JointAngleNode
{
public:
  JointAngleNode() : private_nh_("~")
  {
   if(!private_nh_.getParam("joint/name", config_.name) ||
        !private_nh_.getParam("joint/id", config_.id) ||
        !private_nh_.getParam("joint/reference_position", config_.reference_position) ||
        !private_nh_.getParam("joint/direction", config_.direction) ||
        !private_nh_.getParam("joint/units_per_degree", config_.units_per_degree) ||
        !private_nh_.getParam("joint/min_deg", config_.min_deg) ||
        !private_nh_.getParam("joint/max_deg", config_.max_deg)) {
      throw std::runtime_error("Missing joint parameters; check YAML and launch");
    }
    validateJointConfig(config_);

    servo_pub_ = nh_.advertise<book_arm_viewer::ServoMove>(
   "/book_arm/servo_target", 1, false);
    angle_sub_ = nh_.subscribe(
      "/book_arm/joint_angle_target", 1,
      &JointAngleNode::targetCallback, this);

    ROS_INFO("Joint %s -> ID %d; waiting for angle targets",
             config_.name.c_str(), config_.id);
  }

private:
  void targetCallback(const book_arm_viewer::JointAngleTargetConstPtr &msg)
{
     if (msg->joint_name != config_.name) {
      ROS_WARN("Unknown joint: %s; configured joint: %s",
               msg->joint_name.c_str(), config_.name.c_str());
      return;
    }
    if (msg->duration_ms == 0) {
      ROS_WARN("duration_ms must be greater than zero");
      return;
    }

    int position;
    try {
      position = angleToPosition(config_, msg->angle_deg);
    } catch (const std::exception &error) {
      ROS_WARN("Rejected target: %s", error.what());
      return;
    }

    if (servo_pub_.getNumSubscribers() == 0) {
      ROS_WARN("No ServoMove subscriber yet; command was not sent");
      return;
    }

    book_arm_viewer::ServoMove output;
    output.id = static_cast<std::uint8_t>(config_.id);
    output.position = static_cast<std::uint16_t>(position);
    output.duration_ms = msg->duration_ms;
    servo_pub_.publish(output);

    ROS_INFO("Published: %s %.2f deg -> ID %d, position %d, time %u ms",
             config_.name.c_str(), msg->angle_deg, config_.id, position,
             static_cast<unsigned int>(output.duration_ms));
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  JointConfig config_;
  ros::Publisher servo_pub_;
  ros::Subscriber angle_sub_;
};

int main(int argc,char **argv)
{
  ros::init(argc,argv,"joint_angle_node");
  try{
    JointAngleNode node;
     ros::spin();
}catch (const std::exception &error){
         ROS_FATAL("Angle node failed:%s",error.what());
         return 1;
}
     return 0;
}




