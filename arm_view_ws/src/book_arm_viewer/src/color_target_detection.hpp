#pragma once
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

struct ColorTargetConfig
{
  int hue_low = 170, hue_high = 6, saturation = 140, value = 60;
  double min_area = 150, min_depth = 0.20, max_depth = 1.5;
  double min_depth_coverage = 0.35, depth_band = 0.015, min_depth_inlier_ratio = 0.80;
  int depth_patch_radius = 10, min_depth_samples = 30;
  // Ring sampled just outside the object to estimate the table plane, so the
  // grasp point can sit at half the object height instead of on its top face.
  int ring_gap_px = 8, ring_width_px = 25, min_ring_samples = 200;
  double max_object_height = 0.08, max_ring_delta = 0.15;
};

struct ColorObservation
{
  bool valid = false;
  std::string reason;
  std::vector<cv::Point> contour;
  cv::Point2d pixel;
  double depth = 0, coverage = 0, inlier_ratio = 0;
  // Height-aware extras. depth_mid == depth when no usable table ring exists.
  double table_depth = 0, object_height = 0, depth_mid = 0;
};

inline double targetMedian(std::vector<double> values)
{
  std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
  return values[values.size() / 2];
}

// Input depth is aligned to color and expressed in metres (CV_32FC1).
// No nearest-object fallback or filling of missing depth is performed.
inline ColorObservation detectColorTarget(const cv::Mat& image, const cv::Mat& depth,
                                          const ColorTargetConfig& config)
{
  ColorObservation result;
  cv::Mat hsv, mask;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  if (config.hue_low <= config.hue_high)
    cv::inRange(hsv, cv::Scalar(config.hue_low, config.saturation, config.value),
                cv::Scalar(config.hue_high, 255, 255), mask);
  else
  {
    cv::Mat second;
    cv::inRange(hsv, cv::Scalar(config.hue_low, config.saturation, config.value), cv::Scalar(179, 255, 255), mask);
    cv::inRange(hsv, cv::Scalar(0, config.saturation, config.value), cv::Scalar(config.hue_high, 255, 255), second);
    cv::bitwise_or(mask, second, mask);
  }
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::getStructuringElement(cv::MORPH_ELLIPSE, {3, 3}));
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  int best = -1;
  double area = config.min_area;
  for (std::size_t i = 0; i < contours.size(); ++i)
    if (cv::contourArea(contours[i]) > area) { area = cv::contourArea(contours[i]); best = i; }
  if (best < 0) { result.reason = "NO_COLOR_TARGET"; return result; }
  result.contour = contours[best];
  const auto moments = cv::moments(result.contour);
  result.pixel = {moments.m10 / moments.m00, moments.m01 / moments.m00};

  cv::Mat selected = cv::Mat::zeros(mask.size(), CV_8UC1);
  cv::drawContours(selected, contours, best, cv::Scalar(255), cv::FILLED);
  cv::erode(selected, selected, cv::getStructuringElement(cv::MORPH_ELLIPSE, {5, 5}));
  cv::bitwise_and(selected, mask, selected);
  std::vector<double> depths;
  std::size_t selected_count = 0;
  for (int v = 0; v < selected.rows; v += 2)
    for (int u = 0; u < selected.cols; u += 2)
    {
      if (!selected.at<unsigned char>(v, u)) continue;
      ++selected_count;
      const double z = depth.at<float>(v, u);
      if (std::isfinite(z) && z >= config.min_depth && z <= config.max_depth) depths.push_back(z);
    }
  result.coverage = selected_count ? static_cast<double>(depths.size()) / selected_count : 0;
  if (depths.size() < static_cast<std::size_t>(config.min_depth_samples) || result.coverage < config.min_depth_coverage)
  {
    std::ostringstream reason;
    reason << "DEPTH_COVERAGE valid=" << depths.size() << '/' << selected_count
           << " ratio=" << result.coverage << " required=" << config.min_depth_coverage;
    result.reason = reason.str(); return result;
  }
  const double median_depth = targetMedian(depths);
  const auto inliers = std::count_if(depths.begin(), depths.end(), [&](double z) {
    return std::abs(z - median_depth) <= config.depth_band;
  });
  result.inlier_ratio = static_cast<double>(inliers) / depths.size();
  if (result.inlier_ratio < config.min_depth_inlier_ratio)
  {
    result.reason = "DEPTH_MULTIPLE_SURFACES ratio=" + std::to_string(result.inlier_ratio);
    return result;
  }

  // Pixel centre comes from color geometry, not from which depths happened to
  // survive this frame. Depth comes only from a small, consistent local patch.
  const int cx = cvRound(result.pixel.x), cy = cvRound(result.pixel.y), r = config.depth_patch_radius;
  std::vector<double> patch;
  std::size_t patch_count = 0;
  for (int v = std::max(0, cy - r); v <= std::min(depth.rows - 1, cy + r); ++v)
    for (int u = std::max(0, cx - r); u <= std::min(depth.cols - 1, cx + r); ++u)
    {
      if (!selected.at<unsigned char>(v, u)) continue;
      ++patch_count;
      const double z = depth.at<float>(v, u);
      if (std::isfinite(z) && z >= config.min_depth && z <= config.max_depth &&
          std::abs(z - median_depth) <= config.depth_band) patch.push_back(z);
    }
  if (patch.size() < static_cast<std::size_t>(config.min_depth_samples) ||
      patch.size() < config.min_depth_coverage * patch_count)
  { result.reason = "DEPTH_CENTRE_PATCH_INSUFFICIENT"; return result; }
  result.depth = targetMedian(patch);

  // Estimate the table plane from a ring outside the object silhouette, then
  // evaluate that plane under the object centroid. A plain ring median drifts
  // with the perspective gradient (measured 8 mm -> 2 mm as the ring grows);
  // the fitted plane stays within 1 mm, so the height estimate is usable.
  // Grasp height = top + half the body height, i.e. the middle of the object.
  result.depth_mid = result.depth;
  if (config.ring_gap_px >= 0 && config.ring_width_px > 0 && config.max_object_height > 0)
  {
    cv::Mat inner, outer;
    cv::dilate(selected, inner, cv::getStructuringElement(
        cv::MORPH_ELLIPSE, {2 * config.ring_gap_px + 1, 2 * config.ring_gap_px + 1}));
    cv::dilate(selected, outer, cv::getStructuringElement(
        cv::MORPH_ELLIPSE, {2 * (config.ring_gap_px + config.ring_width_px) + 1,
                            2 * (config.ring_gap_px + config.ring_width_px) + 1}));
    cv::Mat ring;
    cv::subtract(outer, inner, ring);

    // Normal equations for z = a*u + b*v + c over the ring pixels.
    double Suu = 0, Suv = 0, Su = 0, Svv = 0, Sv = 0, Sn = 0, Suz = 0, Svz = 0, Sz = 0;
    std::size_t count = 0;
    for (int v = 0; v < ring.rows; ++v)
      for (int u = 0; u < ring.cols; ++u)
      {
        if (!ring.at<unsigned char>(v, u)) continue;
        const double z = depth.at<float>(v, u);
        if (!std::isfinite(z) || z < config.min_depth || z > config.max_depth ||
            std::abs(z - result.depth) > config.max_ring_delta) continue;
        Suu += double(u) * u; Suv += double(u) * v; Su += u;
        Svv += double(v) * v;  Sv += v;            Sn += 1;
        Suz += u * z;          Svz += v * z;       Sz += z;
        ++count;
      }
    if (count >= static_cast<std::size_t>(config.min_ring_samples))
    {
      cv::Mat A = (cv::Mat_<double>(3, 3) << Suu, Suv, Su,
                                             Suv, Svv, Sv,
                                             Su,  Sv,  Sn);
      cv::Mat b = (cv::Mat_<double>(3, 1) << Suz, Svz, Sz);
      cv::Mat x;
      if (cv::solve(A, b, x, cv::DECOMP_LU))
      {
        const double table = x.at<double>(0) * result.pixel.x +
                             x.at<double>(1) * result.pixel.y + x.at<double>(2);
        const double height = table - result.depth;
        if (std::isfinite(table) && height > 0.002 && height <= config.max_object_height)
        {
          result.table_depth = table;
          result.object_height = height;
          result.depth_mid = result.depth + 0.5 * height;
        }
      }
    }
  }

  result.valid = true;
  result.reason = "FRAME_VALID";
  return result;
}
