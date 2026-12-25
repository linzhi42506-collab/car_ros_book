#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2/LinearMath/Quaternion.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

class CameraPointToBase
{
public:
  CameraPointToBase() : pnh_("~"), listener_(buffer_)
  {
    std::vector<double> translation, rotation;
    pnh_.param("parent_frame", base_, std::string("base_link"));
    pnh_.param("child_frame", camera_root_, std::string("camera_link"));
    pnh_.param("source_frame", optical_, std::string("camera_color_optical_frame"));
    if (base_ != "base_link" || camera_root_ != "camera_link" || optical_ != "camera_color_optical_frame" ||
        !pnh_.getParam("translation", translation) || translation.size() != 3 ||
        !pnh_.getParam("quaternion_xyzw", rotation) || rotation.size() != 4 ||
        !std::all_of(translation.begin(), translation.end(), [](double value) { return std::isfinite(value); }) ||
        !std::all_of(rotation.begin(), rotation.end(), [](double value) { return std::isfinite(value); }))
      throw std::runtime_error("Missing/invalid calibration YAML; no identity fallback is permitted");
    tf2::Quaternion q(rotation[0], rotation[1], rotation[2], rotation[3]);
    if (std::abs(q.length() - 1.0) > 0.01)
      throw std::runtime_error("Calibration quaternion is not normalized");
    q.normalize();
    if (buffer_.canTransform(base_, camera_root_, ros::Time(0), ros::Duration(1.0)))
      throw std::runtime_error("Camera is already connected to base_link; stop the previous external TF publisher");
    geometry_msgs::TransformStamped transform;
    transform.header.stamp = ros::Time::now();
    transform.header.frame_id = base_;
    transform.child_frame_id = camera_root_;
    transform.transform.translation.x = translation[0];
    transform.transform.translation.y = translation[1];
    transform.transform.translation.z = translation[2];
    transform.transform.rotation.x = q.x(); transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z(); transform.transform.rotation.w = q.w();
    broadcaster_.sendTransform(transform);
    point_pub_ = nh_.advertise<geometry_msgs::PointStamped>("/book_camera/point_base", 1);
    point_sub_ = nh_.subscribe("/book_camera/point", 1, &CameraPointToBase::callback, this);
    ROS_WARN("Published calibrated base_link -> camera_link. Output points do not command the arm.");
  }

private:
  void callback(const geometry_msgs::PointStampedConstPtr& input)
  {
    const double age = (ros::Time::now() - input->header.stamp).toSec();
    if (input->header.frame_id != optical_ || input->header.stamp.isZero() || age < -0.1 || age > 1.0 ||
        !std::isfinite(input->point.x) || !std::isfinite(input->point.y) || !std::isfinite(input->point.z))
    {
      ROS_WARN_THROTTLE(2.0, "Rejected stale, invalid or unexpected-frame point");
      return;
    }
    try
    {
      const geometry_msgs::PointStamped output = buffer_.transform(*input, base_, ros::Duration(0.15));
      point_pub_.publish(output);
      ROS_INFO_THROTTLE(1.0, "base_link point: %.3f %.3f %.3f m", output.point.x, output.point.y, output.point.z);
    }
    catch (const tf2::TransformException& error)
    {
      ROS_WARN_THROTTLE(2.0, "Point transform unavailable: %s", error.what());
    }
  }
  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::StaticTransformBroadcaster broadcaster_;
  ros::Publisher point_pub_;
  ros::Subscriber point_sub_;
  std::string base_, camera_root_, optical_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "camera_point_to_base");
  try
  {
    CameraPointToBase node;
    ros::spin();
  }
  catch (const std::exception& error)
  {
    ROS_FATAL("%s", error.what());
    return 1;
  }
  return 0;
}
