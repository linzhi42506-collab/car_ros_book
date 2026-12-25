#pragma once
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

// A Pose represents parent_T_child: p_parent = R * p_child + t.
struct Pose
{
  cv::Matx33d r = cv::Matx33d::eye();
  cv::Vec3d t{0.0, 0.0, 0.0};
};

inline Pose multiply(const Pose& a, const Pose& b)
{
  return {a.r * b.r, a.r * b.t + a.t};
}

inline Pose inverse(const Pose& a)
{
  return {a.r.t(), -(a.r.t() * a.t)};
}

inline double rotationAngle(const cv::Matx33d& r)
{
  const double cosine = (cv::trace(cv::Mat(r))[0] - 1.0) * 0.5;
  return std::acos(std::max(-1.0, std::min(1.0, cosine)));
}

inline Pose meanPose(const std::vector<Pose>& poses)
{
  if (poses.empty())
    throw std::runtime_error("Cannot average zero poses");
  cv::Mat sum = cv::Mat::zeros(3, 3, CV_64F);
  cv::Vec3d translation{0, 0, 0};
  for (const Pose& pose : poses)
  {
    sum += cv::Mat(pose.r);
    translation += pose.t;
  }
  cv::SVD svd(sum);
  cv::Mat correction = cv::Mat::eye(3, 3, CV_64F);
  correction.at<double>(2, 2) = cv::determinant(svd.u * svd.vt) < 0 ? -1.0 : 1.0;
  const cv::Mat rotation = svd.u * correction * svd.vt;
  Pose mean;
  for (int row = 0; row < 3; ++row)
    for (int col = 0; col < 3; ++col)
      mean.r(row, col) = rotation.at<double>(row, col);
  mean.t = translation / static_cast<double>(poses.size());
  return mean;
}

struct HandeyeResult
{
  Pose base_to_camera;
  Pose effector_to_marker;
  double position_rms_m = 0.0;
  double rotation_rms_deg = 0.0;
};

inline HandeyeResult solveEyeToHand(const std::vector<Pose>& base_to_effector,
                                   const std::vector<Pose>& camera_to_marker)
{
  const std::size_t count = base_to_effector.size();
  if (count < 12 || camera_to_marker.size() != count)
    throw std::runtime_error("Need at least 12 paired samples");

  cv::Mat rotation_vectors(static_cast<int>(count) - 1, 3, CV_64F);
  for (std::size_t i = 1; i < count; ++i)
  {
    cv::Vec3d vector;
    cv::Rodrigues(base_to_effector[0].r.t() * base_to_effector[i].r, vector);
    for (int axis = 0; axis < 3; ++axis)
      rotation_vectors.at<double>(static_cast<int>(i) - 1, axis) = vector[axis];
  }
  cv::Mat singular;
  cv::SVD::compute(rotation_vectors, singular);
  if (singular.at<double>(0) < 0.3 || singular.at<double>(1) < 0.10 ||
      singular.at<double>(1) / singular.at<double>(0) < 0.10)
    throw std::runtime_error("Insufficient rotation diversity; include at least two nonparallel rotation axes");

  std::vector<cv::Mat> robot_r, robot_t, marker_r, marker_t;
  for (std::size_t i = 0; i < count; ++i)
  {
    // Eye-to-hand: invert base_T_effector before calling calibrateHandEye.
    const Pose effector_to_base = inverse(base_to_effector[i]);
    robot_r.push_back(cv::Mat(effector_to_base.r).clone());
    robot_t.push_back(cv::Mat(effector_to_base.t).clone());
    marker_r.push_back(cv::Mat(camera_to_marker[i].r).clone());
    marker_t.push_back(cv::Mat(camera_to_marker[i].t).clone());
  }
  cv::Mat r, t;
  cv::calibrateHandEye(robot_r, robot_t, marker_r, marker_t, r, t, cv::CALIB_HAND_EYE_PARK);
  if (!cv::checkRange(r) || !cv::checkRange(t) || r.rows != 3 || r.cols != 3 ||
      std::abs(cv::determinant(r) - 1.0) > 0.01)
    throw std::runtime_error("Solver returned an invalid transform");

  HandeyeResult result;
  for (int row = 0; row < 3; ++row)
  {
    result.base_to_camera.t[row] = t.at<double>(row);
    for (int col = 0; col < 3; ++col)
      result.base_to_camera.r(row, col) = r.at<double>(row, col);
  }
  std::vector<Pose> mount_poses;
  for (std::size_t i = 0; i < count; ++i)
    mount_poses.push_back(multiply(inverse(base_to_effector[i]),
                                  multiply(result.base_to_camera, camera_to_marker[i])));
  result.effector_to_marker = meanPose(mount_poses);
  for (const Pose& pose : mount_poses)
  {
    const double position_error = cv::norm(pose.t - result.effector_to_marker.t);
    const double angle_error = rotationAngle(result.effector_to_marker.r.t() * pose.r);
    result.position_rms_m += position_error * position_error;
    result.rotation_rms_deg += angle_error * angle_error;
  }
  result.position_rms_m = std::sqrt(result.position_rms_m / count);
  result.rotation_rms_deg = std::sqrt(result.rotation_rms_deg / count) * 180.0 / CV_PI;
  return result;
}
