#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <std_srvs/SetBool.h>
#include <cmath>
#include <stdexcept>

// A single ROS callback thread owns the cached command and hold flag.
class BaseVelocityGate
{
public:
  BaseVelocityGate() : pnh_("~")
  {
    pnh_.param("input_topic", input_, std::string("/book_navigation/cmd_vel"));
    pnh_.param("output_topic", output_, std::string("/cmd_vel"));
    pnh_.param("command_timeout_s", timeout_, 0.35);
    if (input_ == output_ || !std::isfinite(timeout_) || timeout_ <= 0)
      throw std::runtime_error("Invalid velocity gate configuration");
    command_pub_ = nh_.advertise<geometry_msgs::Twist>(output_, 1);
    held_pub_ = nh_.advertise<std_msgs::Bool>("/book_base/held", 1, true);
    sub_ = nh_.subscribe(input_, 1, &BaseVelocityGate::command, this);
    service_ = nh_.advertiseService("/book_base/hold", &BaseVelocityGate::hold, this);
    timer_ = nh_.createWallTimer(ros::WallDuration(0.05), &BaseVelocityGate::tick, this);
    publishHeld();
  }
private:
  void command(const geometry_msgs::TwistConstPtr& message)
  {
    const double values[] = {message->linear.x, message->linear.y, message->linear.z,
      message->angular.x, message->angular.y, message->angular.z};
    for (double value : values)
      if (!std::isfinite(value)) { received_ = ros::WallTime(); return; }
    latest_ = *message;
    received_ = ros::WallTime::now();
  }
  void publishHeld()
  { std_msgs::Bool message; message.data = held_; held_pub_.publish(message); }
  bool hold(std_srvs::SetBool::Request& request, std_srvs::SetBool::Response& response)
  {
    held_ = request.data;
    // Releasing never replays a command cached before the release.
    received_ = ros::WallTime();
    command_pub_.publish(geometry_msgs::Twist());
    publishHeld();
    response.success = true;
    response.message = held_ ? "Base velocity held at zero" : "Forwarding new navigation commands";
    return true;
  }
  void tick(const ros::WallTimerEvent&)
  {
    geometry_msgs::Twist command;
    if (!held_ && !received_.isZero() && (ros::WallTime::now() - received_).toSec() <= timeout_)
      command = latest_;
    command_pub_.publish(command);
  }
  ros::NodeHandle nh_, pnh_;
  ros::Publisher command_pub_, held_pub_;
  ros::Subscriber sub_;
  ros::ServiceServer service_;
  ros::WallTimer timer_;
  geometry_msgs::Twist latest_;
  ros::WallTime received_;
  std::string input_, output_;
  double timeout_;
  bool held_ = false;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "book_base_gate");
  try { BaseVelocityGate gate; ros::spin(); }
  catch (const std::exception& error) { ROS_FATAL("%s", error.what()); return 1; }
  return 0;
}
