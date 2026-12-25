#include "color_target_detection.hpp"
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <geometry_msgs/PointStamped.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <boost/bind/bind.hpp>
#include <deque>
#include <limits>
#include <stdexcept>

class ColorTarget
{
public:
  using SyncPolicy = message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image, sensor_msgs::CameraInfo>;
  ColorTarget() : pnh_("~"), listener_(buffer_),
    color_(nh_, "/camera/color/image_raw", 3),
    depth_(nh_, "/camera/aligned_depth_to_color/image_raw", 3),
    info_(nh_, "/camera/color/camera_info", 3), sync_(SyncPolicy(10), color_, depth_, info_)
  {
    sync_.setMaxIntervalDuration(ros::Duration(0.04));
    pnh_.param("hue_low", config_.hue_low, 170); pnh_.param("hue_high", config_.hue_high, 6);
    pnh_.param("saturation_min", config_.saturation, 140); pnh_.param("value_min", config_.value, 60);
    pnh_.param("min_area_px", config_.min_area, 150.0);
    pnh_.param("min_depth_m", config_.min_depth, 0.20); pnh_.param("max_depth_m", config_.max_depth, 1.5);
    pnh_.param("min_depth_coverage", config_.min_depth_coverage, 0.35);
    pnh_.param("depth_inlier_band_m", config_.depth_band, 0.015);
    pnh_.param("min_depth_inlier_ratio", config_.min_depth_inlier_ratio, 0.80);
    pnh_.param("depth_patch_radius_px", config_.depth_patch_radius, 10);
    pnh_.param("min_depth_samples", config_.min_depth_samples, 30);
    pnh_.param("ring_gap_px", config_.ring_gap_px, 8);
    pnh_.param("ring_width_px", config_.ring_width_px, 25);
    pnh_.param("min_ring_samples", config_.min_ring_samples, 40);
    pnh_.param("max_object_height_m", config_.max_object_height, 0.08);
    pnh_.param("max_ring_delta_m", config_.max_ring_delta, 0.15);
    pnh_.param("grasp_height_mode", grasp_height_mode_, std::string("surface"));
    pnh_.param("stable_frames", stable_frames_, 8);
    pnh_.param("stable_duration_s", stable_duration_, 0.4);
    pnh_.param("stable_max_span_m", stable_span_, 0.008);
    pnh_.param("max_frame_gap_s", max_gap_, 0.25);
    if (config_.hue_low < 0 || config_.hue_low > 179 || config_.hue_high < 0 || config_.hue_high > 179 ||
        config_.saturation < 0 || config_.saturation > 255 || config_.value < 0 || config_.value > 255 ||
        !std::isfinite(config_.min_area) || config_.min_area <= 0 || !std::isfinite(config_.min_depth) ||
        !std::isfinite(config_.max_depth) || config_.min_depth <= 0 || config_.max_depth <= config_.min_depth ||
        !std::isfinite(config_.min_depth_coverage) || config_.min_depth_coverage <= 0 || config_.min_depth_coverage > 1 ||
        !std::isfinite(config_.depth_band) || config_.depth_band <= 0 || config_.depth_band > 0.1 ||
        !std::isfinite(config_.min_depth_inlier_ratio) || config_.min_depth_inlier_ratio <= 0.5 || config_.min_depth_inlier_ratio > 1 ||
        config_.depth_patch_radius < 2 || config_.depth_patch_radius > 50 || config_.min_depth_samples < 5 ||
        stable_frames_ < 3 || stable_frames_ > 60 || !std::isfinite(stable_duration_) || stable_duration_ < 0.1 || stable_duration_ > 2 ||
        !std::isfinite(stable_span_) || stable_span_ <= 0 || stable_span_ > 0.03 ||
        !std::isfinite(max_gap_) || max_gap_ <= 0 || max_gap_ > 0.5 ||
        config_.ring_gap_px < 0 || config_.ring_gap_px > 60 ||
        config_.ring_width_px < 5 || config_.ring_width_px > 120 || config_.min_ring_samples < 20 ||
        !std::isfinite(config_.max_object_height) || config_.max_object_height < 0 || config_.max_object_height > 0.2 ||
        !std::isfinite(config_.max_ring_delta) || config_.max_ring_delta <= 0 || config_.max_ring_delta > 0.5 ||
        (grasp_height_mode_ != "surface" && grasp_height_mode_ != "center"))
      throw std::runtime_error("Invalid HSV/depth/stability parameters");
    pub_ = nh_.advertise<geometry_msgs::PointStamped>("/book_vision/target_base", 1);
    raw_ = nh_.advertise<geometry_msgs::PointStamped>("/book_vision/target_base_raw", 1);
    valid_ = nh_.advertise<std_msgs::Bool>("/book_vision/target_valid", 1, true);
    status_ = nh_.advertise<std_msgs::String>("/book_vision/status", 1, true);
    debug_ = nh_.advertise<sensor_msgs::Image>("/book_vision/debug_image", 1);
    publishQuality(false, "WAITING_FOR_IMAGES");
    sync_.registerCallback(boost::bind(&ColorTarget::callback, this,
      boost::placeholders::_1, boost::placeholders::_2, boost::placeholders::_3));
    ROS_INFO("Color target: local coherent depth and temporal stability required; no missing-depth filling");
  }
private:
  void publishQuality(bool valid, const std::string& text)
  {
    std_msgs::Bool flag; flag.data = valid; valid_.publish(flag);
    std_msgs::String status; status.data = text; status_.publish(status);
  }
  void reject(const std::string& text)
  { history_.clear(); publishQuality(false, text); ROS_WARN_THROTTLE(2.0, "Target rejected: %s", text.c_str()); }
  bool stable(geometry_msgs::PointStamped& point)
  {
    if (!history_.empty())
    {
      const double dt = (point.header.stamp - history_.back().header.stamp).toSec();
      if (dt <= 0 || dt > max_gap_) history_.clear();
    }
    history_.push_back(point);
    // Keep enough frames AND enough elapsed time, including at 30/60 Hz.
    while (history_.size() > static_cast<std::size_t>(stable_frames_) &&
           (history_.back().header.stamp - history_[1].header.stamp).toSec() >= stable_duration_)
      history_.pop_front();
    if (history_.size() < static_cast<std::size_t>(stable_frames_) ||
        (history_.back().header.stamp - history_.front().header.stamp).toSec() < stable_duration_)
    { publishQuality(false, "STABILIZING"); return false; }
    std::vector<double> xs, ys, zs;
    for (const auto& sample : history_)
    { xs.push_back(sample.point.x); ys.push_back(sample.point.y); zs.push_back(sample.point.z); }
    const auto span = [](const std::vector<double>& values) {
      const auto range = std::minmax_element(values.begin(), values.end()); return *range.second - *range.first;
    };
    if (std::max({span(xs), span(ys), span(zs)}) > stable_span_)
    { publishQuality(false, "TARGET_UNSTABLE"); return false; }
    const double x = targetMedian(xs), y = targetMedian(ys), z = targetMedian(zs);
    double best = std::numeric_limits<double>::infinity();
    geometry_msgs::Point best_point;
    for (const auto& sample : history_)
    {
      const double d = std::pow(sample.point.x - x, 2) + std::pow(sample.point.y - y, 2) + std::pow(sample.point.z - z, 2);
      if (d < best) { best = d; best_point = sample.point; }
    }
    point.point = best_point;
    return true;
  }
  void callback(const sensor_msgs::ImageConstPtr& color,
                const sensor_msgs::ImageConstPtr& depth,
                const sensor_msgs::CameraInfoConstPtr& info)
  {
    const double age = (ros::Time::now() - color->header.stamp).toSec();
    if (age < -0.1 || age > 1.0 || color->header.frame_id != "camera_color_optical_frame" ||
        color->header.frame_id != depth->header.frame_id || color->header.frame_id != info->header.frame_id ||
        color->width != depth->width || color->height != depth->height ||
        color->width != info->width || color->height != info->height ||
        info->distortion_model != "plumb_bob" || info->D.size() != 5 || info->K[0] <= 0 || info->K[4] <= 0 ||
        !std::all_of(info->K.begin(), info->K.end(), [](double v) { return std::isfinite(v); }) ||
        !std::all_of(info->D.begin(), info->D.end(), [](double v) { return std::isfinite(v); }))
    { reject("INVALID_IMAGE_METADATA_OR_AGE"); return; }
    try
    {
      cv::Mat image = cv_bridge::toCvCopy(color, "bgr8")->image;
      const auto distance = cv_bridge::toCvShare(depth);
      cv::Mat metres;
      if (depth->encoding == "16UC1") distance->image.convertTo(metres, CV_32FC1, 0.001);
      else if (depth->encoding == "32FC1") metres = distance->image;
      else throw std::runtime_error("Expected depth encoding 16UC1 or 32FC1");
      const auto observation = detectColorTarget(image, metres, config_);
      std::string state = observation.reason;
      if (!observation.contour.empty())
      {
        cv::drawContours(image, std::vector<std::vector<cv::Point>>{observation.contour}, 0, cv::Scalar(0, 255, 0), 2);
        cv::circle(image, observation.pixel, config_.depth_patch_radius, cv::Scalar(0, 255, 255), 1);
      }
      if (!observation.valid) reject(state);
      else
      {
        cv::Mat k(3, 3, CV_64F);
        for (int i = 0; i < 9; ++i) k.at<double>(i / 3, i % 3) = info->K[i];
        std::vector<cv::Point2d> rays;
        cv::undistortPoints(std::vector<cv::Point2d>{observation.pixel}, rays, k, cv::Mat(info->D, true));
        const double depth_for_point =
          (grasp_height_mode_ == "center") ? observation.depth_mid : observation.depth;
        geometry_msgs::PointStamped point;
        point.header = color->header;
        point.point.x = rays[0].x * depth_for_point; point.point.y = rays[0].y * depth_for_point; point.point.z = depth_for_point;
        if (!std::isfinite(point.point.x) || !std::isfinite(point.point.y)) throw std::runtime_error("Non-finite deprojection");
        auto output = buffer_.transform(point, "base_link", ros::Duration(0.1));
        raw_.publish(output);
        if (stable(output))
        { pub_.publish(output); publishQuality(true, "STABLE_TARGET"); state = "STABLE_TARGET depth=" + std::to_string(observation.depth); }
        else state = "STABILIZING_OR_MOVING depth=" + std::to_string(observation.depth);
      }
      cv::putText(image, state, {10, 25}, cv::FONT_HERSHEY_SIMPLEX, 0.43, cv::Scalar(0, 255, 255), 1);
      if (debug_.getNumSubscribers()) debug_.publish(cv_bridge::CvImage(color->header, "bgr8", image).toImageMsg());
    }
    catch (const std::exception& error) { reject(std::string("DETECTION_OR_TF_ERROR: ") + error.what()); }
  }
  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  message_filters::Subscriber<sensor_msgs::Image> color_, depth_;
  message_filters::Subscriber<sensor_msgs::CameraInfo> info_;
  message_filters::Synchronizer<SyncPolicy> sync_;
  ros::Publisher pub_, raw_, valid_, status_, debug_;
  ColorTargetConfig config_;
  std::string grasp_height_mode_;
  std::deque<geometry_msgs::PointStamped> history_;
  int stable_frames_;
  double stable_duration_, stable_span_, max_gap_;
};
int main(int argc, char** argv)
{
  ros::init(argc, argv, "color_target");
  try { ColorTarget node; ros::spin(); }
  catch (const std::exception& error) { ROS_FATAL("%s", error.what()); return 1; }
  return 0;
}
