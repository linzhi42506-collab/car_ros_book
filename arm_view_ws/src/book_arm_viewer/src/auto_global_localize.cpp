// 自动全局定位：起点不固定时，调用 /global_localization 并原地旋转直到 AMCL 收敛。
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <std_srvs/Empty.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

class AutoGlobalLocalize
{
public:
  AutoGlobalLocalize() : nh_(), pnh_("~")
  {
    pnh_.param("enabled",      enabled_,   true);
    pnh_.param("cmd_topic",    cmd_topic_, std::string("/book_navigation/cmd_vel"));
    pnh_.param("omega",        omega_,     0.35);
    pnh_.param("step_deg",     step_deg_,  45.0);
    pnh_.param("max_steps",    max_steps_, 8);
    pnh_.param("settle_s",     settle_s_,  1.0);
    pnh_.param("timeout_s",    timeout_s_, 180.0);
    pnh_.param("converge_std", tol_,       0.15);

    if (!std::isfinite(omega_) || omega_ <= 0.0 ||
        !std::isfinite(step_deg_) || step_deg_ <= 0.0 || max_steps_ <= 0)
      throw std::runtime_error("omega/step_deg/max_steps must be positive");

    pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_topic_, 1);
    sub_ = nh_.subscribe("/amcl_pose", 1, &AutoGlobalLocalize::onPose, this);
  }

  void run()
  {
    if (!enabled_) {
      ROS_INFO("auto_global_localize: disabled");
      return;
    }

    ROS_INFO("auto_global_localize: waiting for /global_localization ...");
    if (!ros::service::waitForService("/global_localization", ros::Duration(60.0))) {
      ROS_ERROR("auto_global_localize: /global_localization not available; is amcl running?");
      return;
    }

    ROS_INFO("auto_global_localize: waiting for /scan ...");
    if (!ros::topic::waitForMessage<sensor_msgs::LaserScan>("/scan", ros::Duration(30.0))) {
      ROS_ERROR("auto_global_localize: no laser scan received");
      return;
    }

    ros::topic::waitForMessage<geometry_msgs::PoseWithCovarianceStamped>(
        "/amcl_pose", ros::Duration(5.0));
    spinSleep(2.0);

    if (converged()) {
      ROS_INFO("auto_global_localize: already localized (std %.3f m)", stdXY());
      return;
    }

    ROS_INFO("auto_global_localize: calling /global_localization");
    std_srvs::Empty empty;
    if (!ros::service::call("/global_localization", empty)) {
      ROS_ERROR("auto_global_localize: global_localization call failed");
      return;
    }
    spinSleep(1.0);

    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(timeout_s_);
    for (int i = 0; i < max_steps_ && ros::ok(); ++i) {
      if (ros::WallTime::now() > deadline) break;

      const double degrees = (i % 2 == 0) ? step_deg_ : -step_deg_;
      ROS_INFO("auto_global_localize: step %d/%d, rotate %+.0f deg", i + 1, max_steps_, degrees);

      rotate(degrees);
      spinSleep(settle_s_);

      if (converged()) {
        ROS_INFO("auto_global_localize: converged after step %d (std %.3f m)", i + 1, stdXY());
        stopBase();
        return;
      }
    }

    stopBase();
    ROS_WARN("auto_global_localize: NOT converged (std %.3f m); localize manually in RViz", stdXY());
  }

private:
  void onPose(const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg)
  {
    const auto& c = msg->pose.covariance;
    cov_x_ = c[0];
    cov_y_ = c[7];
    have_pose_ = true;
  }

  double stdXY() const
  {
    if (!have_pose_) return std::numeric_limits<double>::infinity();
    return std::max(std::sqrt(std::max(cov_x_, 0.0)), std::sqrt(std::max(cov_y_, 0.0)));
  }

  bool converged() const { return have_pose_ && stdXY() <= tol_; }

  void spinSleep(double seconds)
  {
    const ros::WallTime end = ros::WallTime::now() + ros::WallDuration(seconds);
    ros::Rate rate(20);
    while (ros::ok() && ros::WallTime::now() < end) {
      ros::spinOnce();
      rate.sleep();
    }
  }

  void stopBase()
  {
    geometry_msgs::Twist zero;
    ros::Rate rate(20);
    for (int i = 0; i < 10 && ros::ok(); ++i) {
      pub_.publish(zero);
      ros::spinOnce();
      rate.sleep();
    }
  }

  void rotate(double degrees)
  {
    const double duration = std::fabs(degrees) * std::acos(-1.0) / 180.0 / omega_;
    const double sign = (degrees >= 0.0) ? 1.0 : -1.0;

    geometry_msgs::Twist twist;
    twist.angular.z = sign * omega_;

    ros::Rate rate(20);
    const ros::WallTime end = ros::WallTime::now() + ros::WallDuration(duration);
    while (ros::ok() && ros::WallTime::now() < end) {
      pub_.publish(twist);
      ros::spinOnce();
      rate.sleep();
    }
    stopBase();
  }

  ros::NodeHandle nh_, pnh_;
  ros::Publisher pub_;
  ros::Subscriber sub_;

  bool enabled_ = true;
  std::string cmd_topic_;
  double omega_ = 0.35;
  double step_deg_ = 45.0;
  int max_steps_ = 8;
  double settle_s_ = 1.0;
  double timeout_s_ = 180.0;
  double tol_ = 0.15;

  double cov_x_ = 0.0, cov_y_ = 0.0;
  bool have_pose_ = false;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "auto_global_localize");
  try {
    AutoGlobalLocalize node;
    node.run();
  } catch (const std::exception& error) {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
