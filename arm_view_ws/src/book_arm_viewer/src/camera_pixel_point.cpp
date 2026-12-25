#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/image_encodings.h>
#include <geometry_msgs/PointStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <boost/bind/bind.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

class CameraPixelPoint
{
public:
  CameraPixelPoint()
    : pnh_("~"),
      depth_sub_(nh_, "/camera/aligned_depth_to_color/image_raw", 5),
      info_sub_(nh_, "/camera/aligned_depth_to_color/camera_info", 5),
      sync_(depth_sub_, info_sub_, 10)
  {
    pnh_.param("pixel_u", pixel_u_, 320);
    pnh_.param("pixel_v", pixel_v_, 240);
    pnh_.param("patch_radius", radius_, 2);
    pnh_.param("min_depth", min_depth_, 0.20);
    pnh_.param("max_depth", max_depth_, 2.0);
    if (radius_ < 0 || radius_ > 10 || !std::isfinite(min_depth_) ||
        !std::isfinite(max_depth_) || min_depth_ <= 0 || max_depth_ <= min_depth_)
      throw std::runtime_error("Invalid patch/depth parameters");

    point_pub_ = nh_.advertise<geometry_msgs::PointStamped>("/book_camera/point", 1);
    sync_.registerCallback(boost::bind(&CameraPixelPoint::callback, this,
                                      boost::placeholders::_1, boost::placeholders::_2));
    ROS_INFO("Pixel=(%d,%d). Waiting for aligned depth and CameraInfo.", pixel_u_, pixel_v_);
  }

private:
  void callback(const sensor_msgs::ImageConstPtr& depth,
                const sensor_msgs::CameraInfoConstPtr& info)
  {
    if ((ros::Time::now() - depth->header.stamp).toSec() > 1.0)
    {
      ROS_WARN_THROTTLE(2.0, "Depth is older than 1 second; no point published.");
      return;
    }
    if (depth->header.frame_id.empty() || depth->header.frame_id != info->header.frame_id ||
        depth->width != info->width || depth->height != info->height ||
        pixel_u_ < 0 || pixel_v_ < 0 || pixel_u_ >= static_cast<int>(depth->width) ||
        pixel_v_ >= static_cast<int>(depth->height))
    {
      ROS_WARN_THROTTLE(2.0, "Pixel, frame or image size mismatch.");
      return;
    }
    if (info->distortion_model != "plumb_bob" || info->D.size() != 5 ||
        !std::all_of(info->K.begin(), info->K.end(), [](double x) { return std::isfinite(x); }) ||
        !std::all_of(info->D.begin(), info->D.end(), [](double x) { return std::isfinite(x); }) ||
        info->K[0] <= 0 || info->K[4] <= 0)
    {
      ROS_WARN_THROTTLE(2.0, "Expected D415 plumb_bob intrinsics with 5 distortion coefficients.");
      return;
    }

    try
    {
      // No encoding conversion: preserve depth units, and share the message buffer.
      const cv_bridge::CvImageConstPtr image = cv_bridge::toCvShare(depth);
      std::vector<double> samples;
      for (int v = std::max(0, pixel_v_ - radius_);
           v <= std::min(image->image.rows - 1, pixel_v_ + radius_); ++v)
        for (int u = std::max(0, pixel_u_ - radius_);
             u <= std::min(image->image.cols - 1, pixel_u_ + radius_); ++u)
        {
          double z = 0.0;
          if (depth->encoding == sensor_msgs::image_encodings::TYPE_16UC1)
            z = image->image.at<std::uint16_t>(v, u) * 0.001; // RealSense ROS: mm -> m
          else if (depth->encoding == sensor_msgs::image_encodings::TYPE_32FC1)
            z = image->image.at<float>(v, u);                // metres
          else
          {
            ROS_ERROR_THROTTLE(2.0, "Unsupported depth encoding: %s", depth->encoding.c_str());
            return;
          }
          if (std::isfinite(z) && z >= min_depth_ && z <= max_depth_)
            samples.push_back(z);
        }
      if (samples.empty())
      {
        ROS_WARN_THROTTLE(2.0, "No valid depth near selected pixel; no point published.");
        return;
      }
      std::sort(samples.begin(), samples.end());
      const double z = samples[samples.size() / 2];

      cv::Mat k(3, 3, CV_64F);
      for (int i = 0; i < 9; ++i)
        k.at<double>(i / 3, i % 3) = info->K[i];
      const cv::Mat distortion(info->D, true);
      const std::vector<cv::Point2d> pixels{cv::Point2d(pixel_u_, pixel_v_)};
      std::vector<cv::Point2d> rays;
      // No P supplied: output is the undistorted normalized ray (x/z, y/z).
      cv::undistortPoints(pixels, rays, k, distortion);
      if (rays.empty() || !std::isfinite(rays[0].x) || !std::isfinite(rays[0].y))
        return;

      geometry_msgs::PointStamped point;
      point.header = depth->header;
      point.point.x = rays[0].x * z;
      point.point.y = rays[0].y * z;
      point.point.z = z;
      point_pub_.publish(point);
      ROS_INFO_THROTTLE(1.0, "%s: X=%.3f Y=%.3f Z=%.3f m (pixel %d,%d)",
                        point.header.frame_id.c_str(), point.point.x,
                        point.point.y, point.point.z, pixel_u_, pixel_v_);
    }
    catch (const std::exception& e)
    {
      ROS_ERROR_THROTTLE(2.0, "Depth conversion failed: %s", e.what());
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  message_filters::Subscriber<sensor_msgs::Image> depth_sub_;
  message_filters::Subscriber<sensor_msgs::CameraInfo> info_sub_;
  message_filters::TimeSynchronizer<sensor_msgs::Image, sensor_msgs::CameraInfo> sync_;
  ros::Publisher point_pub_;
  int pixel_u_, pixel_v_, radius_;
  double min_depth_, max_depth_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "camera_pixel_point");
  try
  {
    CameraPixelPoint node;
    ros::spin();
  }
  catch (const std::exception& e)
  {
    ROS_FATAL("%s", e.what());
    return 1;
  }
  return 0;
}
