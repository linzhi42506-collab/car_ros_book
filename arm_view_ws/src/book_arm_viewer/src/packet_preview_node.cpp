
#include <array>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <sstream>

#include <ros/ros.h>
#include <book_arm_viewer/ServoTarget.h>
#include "arm_protocol.hpp"

class PacketPreviewNode
{
public:
  PacketPreviewNode()
  {
    subscriber_ = nh_.subscribe(
      "/book_arm/raw_target", 10,
      &PacketPreviewNode::targetCallback, this);
    ROS_INFO("???????? /book_arm/raw_target??????");
  }

private:
  void targetCallback(const book_arm_viewer::ServoTargetConstPtr &msg)
  {
    std::array<int, 6> positions{};
    for (std::size_t i = 0; i < positions.size(); ++i) {
      positions[i] = msg->positions[i];
    }

    try {
      const std::vector<std::uint8_t> packet =
        buildSixServoPacket(positions, msg->duration_ms);

      std::ostringstream output;
      output << std::uppercase << std::hex << std::setfill('0');
      for (std::uint8_t byte : packet) {
        output << std::setw(2) << static_cast<unsigned int>(byte) << ' ';
      }
      ROS_INFO_STREAM("????" << packet.size() << " ???" << output.str());
    } catch (const std::exception &error) {
      ROS_WARN("?????%s", error.what());
    }
  }

  ros::NodeHandle nh_;
  ros::Subscriber subscriber_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "packet_preview_node");
  PacketPreviewNode node;
  ros::spin();
  return 0;
}
