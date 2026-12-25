#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <stdexcept>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <serial/serial.h>
#include <book_arm_viewer/ServoMove.h>
#include <book_arm_viewer/ServoTarget.h>

#include "arm_protocol.hpp"

class ArmSerialDriver
{
public:
  ArmSerialDriver() : private_nh_("~")
  {
    std::string port;
    int baud;
    private_nh_.param<std::string>("port", port, "/dev/learm");
    private_nh_.param<int>("baud", baud, 9600);
    if (baud != 9600) {
      throw std::invalid_argument("Expected baud rate 9600");
    }

    serial_port_.setPort(port);
    serial_port_.setBaudrate(baud);
    serial_port_.setBytesize(serial::eightbits);
    serial_port_.setParity(serial::parity_none);
    serial_port_.setStopbits(serial::stopbits_one);
    serial_port_.setFlowcontrol(serial::flowcontrol_none);
    serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
    serial_port_.setTimeout(timeout);
    serial_port_.open();
    if (!serial_port_.isOpen()) {
      throw std::runtime_error("Serial port did not open");
    }

    target_sub_ = nh_.subscribe(
      "/book_arm/servo_target", 1,
      &ArmSerialDriver::singleCallback, this);
    all_target_sub_ = nh_.subscribe(
      "/book_arm/raw_target", 1,
      &ArmSerialDriver::allCallback, this);
    ROS_INFO("Serial open: %s; waiting for single or six-servo commands", port.c_str());
  }

  ~ArmSerialDriver()
  {
    try {
      if (serial_port_.isOpen()) {
        serial_port_.close();
      }
    } catch (const std::exception &error) {
      ROS_WARN("Serial close failed: %s", error.what());
    }
  }

private:
  bool sendPacket(const std::vector<std::uint8_t> &packet)
  {
    try {
      const std::size_t written = serial_port_.write(packet);
      if (written != packet.size()) {
        ROS_ERROR_STREAM("Partial serial write: " << written << "/" << packet.size());
        ros::shutdown();
        return false;
      }
      ROS_INFO("Serial wrote %zu bytes", written);
      return true;
    } catch (const std::exception &error) {
      ROS_ERROR("Serial write failed: %s", error.what());
      ros::shutdown();
      return false;
    }
  }

  void singleCallback(const book_arm_viewer::ServoMoveConstPtr &msg)
  {
    std::vector<std::uint8_t> packet;
    try {
      packet = buildSingleServoPacket(msg->id, msg->position, msg->duration_ms);
    } catch (const std::invalid_argument &error) {
      ROS_WARN("Rejected single target: %s", error.what());
      return;
    }
    if (sendPacket(packet)) {
      ROS_INFO("Single target: ID=%u, position=%u",
               static_cast<unsigned int>(msg->id),
               static_cast<unsigned int>(msg->position));
    }
  }

  void allCallback(const book_arm_viewer::ServoTargetConstPtr &msg)
  {
    std::array<int, 6> positions;
    for (std::size_t i = 0; i < positions.size(); ++i) {
      positions[i] = msg->positions[i];
    }

    std::vector<std::uint8_t> packet;
    try {
      packet = buildSixServoPacket(positions, msg->duration_ms);
    } catch (const std::invalid_argument &error) {
      ROS_WARN("Rejected complete target: %s", error.what());
      return;
    }
    if (sendPacket(packet)) {
      ROS_INFO("Six-servo target sent: duration=%u ms",
               static_cast<unsigned int>(msg->duration_ms));
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  serial::Serial serial_port_;
  ros::Subscriber target_sub_;
  ros::Subscriber all_target_sub_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_serial_driver");
  try {
    ArmSerialDriver node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("Driver failed: %s", error.what());
    return 1;
  }
  return 0;
}
