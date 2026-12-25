#include <exception>
#include <string>

#include <ros/ros.h>
#include <geometry_msgs/TransformStamped.h>
#include <tf2/exceptions.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

class ModelPoseReader
{
public:
  ModelPoseReader() : private_nh_("~"), listener_(buffer_)
  {
    private_nh_.param<std::string>("base_frame", base_frame_, "base_link");//??????????base_link
    private_nh_.param<std::string>("tip_frame", tip_frame_, "sixth");
    timer_ = nh_.createTimer(
      ros::Duration(1.0), &ModelPoseReader::timerCallback, this);//????ModelPoseReader:????
    ROS_INFO("Reading model pose: %s <- %s",
             base_frame_.c_str(), tip_frame_.c_str());
  }

private:
  void timerCallback(const ros::TimerEvent &)
  {
    geometry_msgs::TransformStamped pose;//????????? TF ?????????? xyz???????? ID?????geometry_msgs???????TransformStamped??????????
    try {
      pose = buffer_.lookupTransform(base_frame_, tip_frame_, ros::Time(0));//??????
    } catch (const tf2::TransformException &error) {
      ROS_WARN_THROTTLE(3.0, "Waiting for model TF: %s", error.what());
      return;
    }

    const geometry_msgs::Vector3 &p = pose.transform.translation;
    const geometry_msgs::Quaternion &q = pose.transform.rotation;
    const tf2::Quaternion rotation(q.x, q.y, q.z, q.w);
    double roll, pitch, yaw;
    tf2::Matrix3x3(rotation).getRPY(roll, pitch, yaw);
    const double rad_to_deg = 180.0 / 3.14159265358979323846;

    ROS_INFO("%s relative to %s: xyz[m]=(%.4f, %.4f, %.4f), "
             "RPY[deg]=(%.1f, %.1f, %.1f)",
             tip_frame_.c_str(), base_frame_.c_str(),
             p.x, p.y, p.z,
             roll * rad_to_deg, pitch * rad_to_deg, yaw * rad_to_deg);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  ros::Timer timer_;
  std::string base_frame_;
  std::string tip_frame_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "model_pose_reader");
  try {
    ModelPoseReader node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("Model pose reader failed: %s", error.what());
    return 1;
  }
  return 0;
}

