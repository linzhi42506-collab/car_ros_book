#include "handeye_math.hpp"
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/JointState.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_srvs/Trigger.h>
#include <actionlib_msgs/GoalStatusArray.h>
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/aruco.hpp>
#include <boost/bind/bind.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

inline Pose fromTransform(const geometry_msgs::Transform& transform)
{
  const auto& q = transform.rotation;
  tf2::Matrix3x3 rotation(tf2::Quaternion(q.x, q.y, q.z, q.w));
  Pose result;
  result.t = cv::Vec3d(transform.translation.x, transform.translation.y, transform.translation.z);
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      result.r(row, col) = rotation[row][col];
  return result;
}

inline tf2::Quaternion quaternion(const Pose& pose)
{
  tf2::Matrix3x3 matrix(pose.r(0, 0), pose.r(0, 1), pose.r(0, 2),
                       pose.r(1, 0), pose.r(1, 1), pose.r(1, 2),
                       pose.r(2, 0), pose.r(2, 1), pose.r(2, 2));
  tf2::Quaternion q;
  matrix.getRotation(q);
  return q.normalized();
}

// Generate a vector marker: black square=40 mm; full page=60 mm.
inline void makeMarker(const std::string& path)
{
  cv::Mat marker;
  cv::aruco::drawMarker(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50), 7, 6, marker);
  std::ofstream stream(path);
  if (!stream)
    throw std::runtime_error("Cannot write marker SVG");
  stream << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"60mm\" height=\"60mm\" viewBox=\"0 0 60 60\">\n"
         << "<rect width=\"60\" height=\"60\" fill=\"white\"/>\n";
  stream << std::setprecision(12);
  for (int row = 0; row < 6; ++row)
    for (int col = 0; col < 6; ++col)
      if (marker.at<unsigned char>(row, col) == 0)
        stream << "<rect x=\"" << 10.0 + col * 40.0 / 6.0 << "\" y=\"" << 10.0 + row * 40.0 / 6.0
               << "\" width=\"" << 40.0 / 6.0 << "\" height=\"" << 40.0 / 6.0 << "\" fill=\"black\"/>\n";
  stream << "</svg>\n";
}

class HandeyeCalibrator
{
public:
  HandeyeCalibrator()
    : pnh_("~"), listener_(buffer_),
      image_sub_(nh_, "/camera/color/image_raw", 3),
      info_sub_(nh_, "/camera/color/camera_info", 3), sync_(image_sub_, info_sub_, 6)
  {
    pnh_.param("marker_id", marker_id_, 7);
    pnh_.param("marker_size_m", marker_size_, 0.04);
    pnh_.param("output_file", output_file_, std::string(""));
    pnh_.param("max_position_rms_m", max_position_rms_, 0.015);
    pnh_.param("max_rotation_rms_deg", max_rotation_rms_, 3.0);
    if (marker_id_ < 0 || marker_id_ >= 50 || !std::isfinite(marker_size_) || marker_size_ <= 0 ||
        output_file_.empty() || output_file_[0] != '/')
      throw std::runtime_error("Invalid marker parameters or nonabsolute output_file");
    dictionary_ = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    parameters_ = cv::aruco::DetectorParameters::create();
    parameters_->cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
    pose_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/book_handeye/marker_pose", 1);
    image_pub_ = nh_.advertise<sensor_msgs::Image>("/book_handeye/debug_image", 1);
    status_sub_ = nh_.subscribe("/book_arm_controller/follow_joint_trajectory/status", 1,
                               &HandeyeCalibrator::statusCallback, this);
    state_sub_ = nh_.subscribe<sensor_msgs::JointState>("/book_arm/estimated_joint_states", 1,
      [this](const sensor_msgs::JointStateConstPtr& message) { state_stamp_ = message->header.stamp; });
    take_service_ = nh_.advertiseService("/book_handeye/take_sample", &HandeyeCalibrator::take, this);
    undo_service_ = nh_.advertiseService("/book_handeye/undo_sample", &HandeyeCalibrator::undo, this);
    solve_service_ = nh_.advertiseService("/book_handeye/solve", &HandeyeCalibrator::solve, this);
    check_service_ = nh_.advertiseService("/book_handeye/check_sample", &HandeyeCalibrator::check, this);
    sync_.registerCallback(boost::bind(&HandeyeCalibrator::imageCallback, this,
                                      boost::placeholders::_1, boost::placeholders::_2));
    ROS_WARN("State source is a command estimate. Stop at each pose before take_sample; this node never moves the arm.");
  }

private:
  void statusCallback(const actionlib_msgs::GoalStatusArrayConstPtr& message)
  {
    status_stamp_ = ros::Time::now();
    arm_busy_ = false;
    for (const auto& status : message->status_list)
      if (status.status == 0 || status.status == 1 || status.status == 6 || status.status == 7)
        arm_busy_ = true;
  }

  void imageCallback(const sensor_msgs::ImageConstPtr& image,
                     const sensor_msgs::CameraInfoConstPtr& info)
  {
    valid_marker_ = false;
    if (image->header.frame_id != "camera_color_optical_frame" ||
        info->header.frame_id != image->header.frame_id ||
        image->width != info->width || image->height != info->height ||
        info->distortion_model != "plumb_bob" || info->D.size() != 5 ||
        info->K[0] <= 0 || info->K[4] <= 0)
      return;
    try
    {
      cv::Mat frame = cv_bridge::toCvCopy(image, "bgr8")->image;
      cv::Mat k(3, 3, CV_64F);
      for (int i = 0; i < 9; ++i)
        k.at<double>(i / 3, i % 3) = info->K[i];
      const cv::Mat distortion(info->D, true);
      std::vector<int> ids;
      std::vector<std::vector<cv::Point2f>> corners;
      cv::aruco::detectMarkers(frame, dictionary_, corners, ids, parameters_);
      if (!ids.empty())
        cv::aruco::drawDetectedMarkers(frame, corners, ids);
      for (std::size_t i = 0; i < ids.size(); ++i)
      {
        if (ids[i] != marker_id_)
          continue;
        std::vector<cv::Vec3d> rvecs, tvecs;
        cv::aruco::estimatePoseSingleMarkers(std::vector<std::vector<cv::Point2f>>{corners[i]},
                                            marker_size_, k, distortion, rvecs, tvecs);
        if (tvecs.empty() || tvecs[0][2] <= 0 || !cv::checkRange(cv::Mat(tvecs[0])) ||
            !cv::checkRange(cv::Mat(rvecs[0])))
          continue;
        const float half = static_cast<float>(marker_size_ * 0.5);
        const std::vector<cv::Point3f> model{{-half, half, 0}, {half, half, 0},
                                            {half, -half, 0}, {-half, -half, 0}};
        std::vector<cv::Point2f> projected;
        cv::projectPoints(model, rvecs[0], tvecs[0], k, distortion, projected);
        double squared_error = 0;
        for (int j = 0; j < 4; ++j)
          squared_error += cv::norm(projected[j] - corners[i][j]) * cv::norm(projected[j] - corners[i][j]);
        if (std::sqrt(squared_error / 4.0) > 1.5)
          continue;
        cv::Rodrigues(rvecs[0], marker_pose_.r);
        marker_pose_.t = tvecs[0];
        marker_stamp_ = image->header.stamp;
        valid_marker_ = true;
        geometry_msgs::PoseStamped message;
        message.header = image->header;
        message.pose.position.x = marker_pose_.t[0];
        message.pose.position.y = marker_pose_.t[1];
        message.pose.position.z = marker_pose_.t[2];
        const tf2::Quaternion q = quaternion(marker_pose_);
        message.pose.orientation.x = q.x(); message.pose.orientation.y = q.y();
        message.pose.orientation.z = q.z(); message.pose.orientation.w = q.w();
        pose_pub_.publish(message);
        cv::drawFrameAxes(frame, k, distortion, rvecs[0], tvecs[0], marker_size_ * 0.5);
      }
      if (image_pub_.getNumSubscribers() > 0)
        image_pub_.publish(cv_bridge::CvImage(image->header, "bgr8", frame).toImageMsg());
    }
    catch (const std::exception& error)
    {
      ROS_ERROR_THROTTLE(2.0, "Marker detection: %s", error.what());
    }
  }

  bool currentPair(Pose& robot, Pose& marker, std::string& reason)
  {
    bool dry_run = true;
    if (!nh_.getParam("/book_arm_hardware/dry_run", dry_run) || dry_run)
    {
      reason = "Real samples require the lesson18/19 bridge with dry_run=false";
      return false;
    }
    const ros::Time now = ros::Time::now();
    const double age = (now - marker_stamp_).toSec();
    if (!valid_marker_ || age < -0.1 || age > 0.5)
    {
      reason = "No fresh marker pose; show the complete marker to the camera";
      return false;
    }
    if (state_stamp_.isZero() || (now - state_stamp_).toSec() > 0.5 ||
        status_stamp_.isZero() || (now - status_stamp_).toSec() > 2.0 || arm_busy_)
    {
      reason = "Arm trajectory status missing or busy; wait for execution to finish";
      return false;
    }
    try
    {
      robot = fromTransform(buffer_.lookupTransform("base_link", "sixth", marker_stamp_, ros::Duration(0.2)).transform);
      const Pose earlier = fromTransform(buffer_.lookupTransform("base_link", "sixth", marker_stamp_ - ros::Duration(0.4), ros::Duration(0.2)).transform);
      if (cv::norm(robot.t - earlier.t) > 0.001 || rotationAngle(earlier.r.t() * robot.r) > 0.01)
      {
        reason = "Robot state is still changing; stop and wait one second";
        return false;
      }
      marker = marker_pose_;
      return true;
    }
    catch (const tf2::TransformException& error)
    {
      reason = error.what();
      return false;
    }
  }

  bool take(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    Pose robot, marker;
    if (!currentPair(robot, marker, response.message))
      return true;
    for (const Pose& existing : robot_samples_)
      if (cv::norm(robot.t - existing.t) < 0.005 && rotationAngle(existing.r.t() * robot.r) < 0.08)
      {
        response.message = "Pose duplicates an existing sample; change wrist/base orientation";
        return true;
      }
    robot_samples_.push_back(robot);
    marker_samples_.push_back(marker);
    solved_ = false;
    response.success = true;
    response.message = "Sample saved in memory; count=" + std::to_string(robot_samples_.size());
    return true;
  }

  bool undo(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    if (robot_samples_.empty())
      response.message = "No sample to remove";
    else
    {
      robot_samples_.pop_back(); marker_samples_.pop_back(); solved_ = false;
      response.success = true;
      response.message = "Last sample removed; count=" + std::to_string(robot_samples_.size());
    }
    return true;
  }

  bool solve(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    try
    {
      const HandeyeResult candidate = solveEyeToHand(robot_samples_, marker_samples_);
      std::ostringstream summary;
      summary << "position RMS=" << candidate.position_rms_m << " m, rotation RMS=" << candidate.rotation_rms_deg << " deg";
      if (candidate.position_rms_m > max_position_rms_ || candidate.rotation_rms_deg > max_rotation_rms_)
        throw std::runtime_error("Inconsistent samples: " + summary.str());
      const Pose root_to_optical = fromTransform(buffer_.lookupTransform("camera_link", "camera_color_optical_frame", ros::Time(0), ros::Duration(1.0)).transform);
      const Pose base_to_root = multiply(candidate.base_to_camera, inverse(root_to_optical));
      const tf2::Quaternion q = quaternion(base_to_root);
      cv::FileStorage samples(output_file_ + ".samples.yml", cv::FileStorage::WRITE);
      if (!samples.isOpened())
        throw std::runtime_error("Cannot write sample file; check output directory");
      samples << "base_T_effector" << "[";
      for (const Pose& pose : robot_samples_)
        samples << "{" << "R" << cv::Mat(pose.r) << "t" << cv::Mat(pose.t) << "}";
      samples << "]" << "camera_T_marker" << "[";
      for (const Pose& pose : marker_samples_)
        samples << "{" << "R" << cv::Mat(pose.r) << "t" << cv::Mat(pose.t) << "}";
      samples << "]";
      samples.release();
      std::ofstream stream(output_file_);
      if (!stream)
        throw std::runtime_error("Cannot write output_file");
      stream << std::setprecision(17)
             << "# Candidate eye-to-hand calibration; verify on unused poses.\n"
             << "parent_frame: base_link\nchild_frame: camera_link\nsource_frame: camera_color_optical_frame\n"
             << "translation: [" << base_to_root.t[0] << ", " << base_to_root.t[1] << ", " << base_to_root.t[2] << "]\n"
             << "quaternion_xyzw: [" << q.x() << ", " << q.y() << ", " << q.z() << ", " << q.w() << "]\n"
             << "state_source: command_estimate\nsample_count: " << robot_samples_.size()
             << "\nmarker_id: " << marker_id_ << "\nmarker_size_m: " << marker_size_
             << "\ntrain_position_rms_m: " << candidate.position_rms_m
             << "\ntrain_rotation_rms_deg: " << candidate.rotation_rms_deg << "\n";
      stream.flush();
      if (!stream)
        throw std::runtime_error("Failed while writing calibration");
      result_ = candidate; solved_ = true;
      response.success = true;
      response.message = summary.str() + "; candidate saved: " + output_file_ + "; use check_sample on unused poses";
    }
    catch (const std::exception& error)
    {
      response.message = error.what();
    }
    return true;
  }

  bool check(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    if (!solved_)
    {
      response.message = "Solve successfully in this process before check_sample";
      return true;
    }
    Pose robot, marker;
    if (!currentPair(robot, marker, response.message))
      return true;
    for (const Pose& existing : robot_samples_)
      if (cv::norm(robot.t - existing.t) < 0.005 && rotationAngle(existing.r.t() * robot.r) < 0.08)
      {
        response.message = "Check requires a pose not used for solving; change pose without calling take_sample";
        return true;
      }
    const Pose predicted = multiply(robot, result_.effector_to_marker);
    const Pose observed = multiply(result_.base_to_camera, marker);
    const double position_error = cv::norm(predicted.t - observed.t);
    const double rotation_error = rotationAngle(predicted.r.t() * observed.r) * 180.0 / CV_PI;
    std::ostringstream summary;
    summary << "Unused-pose error: " << position_error << " m, " << rotation_error << " deg";
    response.success = position_error <= max_position_rms_ && rotation_error <= max_rotation_rms_;
    response.message = summary.str();
    return true;
  }

  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  message_filters::Subscriber<sensor_msgs::Image> image_sub_;
  message_filters::Subscriber<sensor_msgs::CameraInfo> info_sub_;
  message_filters::TimeSynchronizer<sensor_msgs::Image, sensor_msgs::CameraInfo> sync_;
  ros::Publisher pose_pub_, image_pub_;
  ros::Subscriber status_sub_, state_sub_;
  ros::ServiceServer take_service_, undo_service_, solve_service_, check_service_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> parameters_;
  int marker_id_;
  double marker_size_, max_position_rms_, max_rotation_rms_;
  std::string output_file_;
  Pose marker_pose_;
  ros::Time marker_stamp_, status_stamp_, state_stamp_;
  bool valid_marker_ = false, arm_busy_ = true, solved_ = false;
  std::vector<Pose> robot_samples_, marker_samples_;
  HandeyeResult result_;
};

int main(int argc, char** argv)
{
  try
  {
    if (argc == 3 && std::string(argv[1]) == "--make-marker")
    {
      makeMarker(argv[2]);
      return 0;
    }
    ros::init(argc, argv, "book_handeye_calibrator");
    HandeyeCalibrator node;
    ros::spin();
  }
  catch (const std::exception& error)
  {
    std::cerr << error.what() << std::endl;
    return 1;
  }
  return 0;
}
