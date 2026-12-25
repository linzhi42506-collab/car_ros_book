
#include <exception>
#include <stdexcept>
#include <string>

#include <ros/ros.h>
#include <serial/serial.h>

class ArmSerialProbe
{
public:
  ArmSerialProbe() : private_nh_("~")
  {
    std::string port;
    int baud;
    private_nh_.param<std::string>("port", port, "/dev/learm");
    private_nh_.param<int>("baud", baud, 9600);
    if (baud != 9600) {
      throw std::invalid_argument("the class only using 9600 bps");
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
      throw std::runtime_error("UART not open");
    }
    ROS_INFO("UART oened%s,%d;the class dont send data", port.c_str(), baud);
  }

  ~ArmSerialProbe()
  {
    try {
      if (serial_port_.isOpen()) {
        serial_port_.close();
      }
    } catch (const std::exception &error) {
      ROS_WARN("close error%s", error.what());
    }
  }

private:
  ros::NodeHandle private_nh_;
  serial::Serial serial_port_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_serial_probe");
  try {
    ArmSerialProbe node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("UART connect error%s", error.what());
    return 1;
  }
  return 0;
}
