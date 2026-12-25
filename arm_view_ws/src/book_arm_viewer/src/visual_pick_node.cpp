#include "directional_ik.hpp"
#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <sensor_msgs/JointState.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>
#include <std_srvs/SetBool.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>
#include <moveit_msgs/GetPlanningScene.h>
#include <moveit_msgs/DisplayTrajectory.h>
#include <moveit/robot_state/conversions.h>
#include <mutex>
#include <memory>
#include <stdexcept>
#include <sstream>

class VisualPick
{
public:
  VisualPick() : pnh_("~"), arm_("line_arm")
  {
    pnh_.param("target_topic", target_topic_, std::string("/book_vision/target_base"));
    pnh_.param("allow_execution", allow_execution_, false);
    pnh_.param("require_odom", require_odom_, false);
    pnh_.param("enforce_downward", enforce_downward_, false);
    pnh_.param("require_stable_target", require_stable_target_, true);
    pnh_.param("approach_height_m", approach_, 0.06);
    pnh_.param("surface_to_tcp_z_m", offset_, 0.0);
    pnh_.param("surface_to_tcp_x_m", offset_x_, 0.0);
    pnh_.param("surface_to_tcp_y_m", offset_y_, 0.0);
    pnh_.param("cartesian_step_m", step_, 0.003);
    pnh_.param("plan_lifetime_s", lifetime_, 120.0);
    pnh_.param("velocity_scaling", velocity_, 0.25);
    pnh_.param("acceleration_scaling", acceleration_, 0.25);
    if (!std::isfinite(approach_) || approach_ < 0.01 || approach_ > 0.15 ||
        !std::isfinite(offset_) || std::abs(offset_) > 0.10 ||
        !std::isfinite(offset_x_) || std::abs(offset_x_) > 0.10 ||
        !std::isfinite(offset_y_) || std::abs(offset_y_) > 0.10 ||
        !std::isfinite(step_) || step_ < 0.001 || step_ > 0.01 ||
        !std::isfinite(lifetime_) || lifetime_ <= 0 ||
        !std::isfinite(velocity_) || velocity_ <= 0 || velocity_ > 1 ||
        !std::isfinite(acceleration_) || acceleration_ <= 0 || acceleration_ > 1)
      throw std::runtime_error("Invalid pick configuration");
    arm_.setEndEffectorLink("tool_tcp");
    arm_.setPoseReferenceFrame("base_link");
    arm_.setPlanningTime(8.0);
    arm_.setMaxVelocityScalingFactor(velocity_);
    arm_.setMaxAccelerationScalingFactor(acceleration_);
    target_sub_ = nh_.subscribe(target_topic_, 1, &VisualPick::targetCallback, this);
    quality_sub_ = nh_.subscribe<std_msgs::Bool>("/book_vision/target_valid", 1,
      [this](const std_msgs::BoolConstPtr& m) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        target_valid_ = m->data; quality_stamp_ = ros::Time::now();
      });
    state_sub_ = nh_.subscribe<sensor_msgs::JointState>("/book_arm/estimated_joint_states", 1,
      [this](const sensor_msgs::JointStateConstPtr& m) { std::lock_guard<std::mutex> lock(data_mutex_); state_stamp_ = m->header.stamp; });
    odom_sub_ = nh_.subscribe<nav_msgs::Odometry>("/odom", 1,
      [this](const nav_msgs::OdometryConstPtr& m) {
        std::lock_guard<std::mutex> lock(data_mutex_);
        odom_stamp_ = m->header.stamp;
        const auto& t = m->twist.twist;
        base_moving_ = std::hypot(t.linear.x, t.linear.y) > 0.02 || std::abs(t.angular.z) > 0.04;
      });
    gripper_ = nh_.serviceClient<std_srvs::SetBool>("/book_arm/gripper");
    scene_client_ = nh_.serviceClient<moveit_msgs::GetPlanningScene>("/get_planning_scene");
    preview_ = nh_.advertise<moveit_msgs::DisplayTrajectory>("/book_pick/display_trajectory", 1, true);
    poses_ = nh_.advertise<geometry_msgs::PoseArray>("/book_pick/waypoints", 1, true);
    status_ = nh_.advertise<std_msgs::String>("/book_pick/status", 1, true);
    plan_service_ = nh_.advertiseService("/book_pick/plan", &VisualPick::plan, this);
    execute_service_ = nh_.advertiseService("/book_pick/execute", &VisualPick::execute, this);
    reach_service_ = nh_.advertiseService("/book_pick/reach", &VisualPick::reach, this);
    publishStatus("READY: waiting for a target; no motion on image callbacks");
  }
private:
  void publishStatus(const std::string& text)
  { std_msgs::String m; m.data = text; status_.publish(m); ROS_INFO("%s", text.c_str()); }
  // The first arm joint rotates about a fixed vertical axis; with the group set
  // to zero, the origin of link "second" IS that axis. Radial distance from it
  // is the number that actually limits how far forward the arm can reach.
  Eigen::Vector3d yawAxisPoint(const moveit::core::RobotState& state,
                               const moveit::core::JointModelGroup* group)
  {
    moveit::core::RobotState zero(state);
    zero.setJointGroupPositions(group, std::vector<double>(group->getVariableCount(), 0.0));
    zero.update();
    return zero.getGlobalLinkTransform("second").translation();
  }
  double radialDistance(const Eigen::Vector3d& point, const moveit::core::RobotState& state,
                        const moveit::core::JointModelGroup* group)
  {
    const Eigen::Vector3d axis = yawAxisPoint(state, group);
    return std::hypot(point.x() - axis.x(), point.y() - axis.y());
  }
  void targetCallback(const geometry_msgs::PointStampedConstPtr& message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_ = *message;
  }
  geometry_msgs::PointStamped snapshot()
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    const ros::Time now = ros::Time::now();
    const double quality_age = (now - quality_stamp_).toSec();
    if (require_stable_target_ && (!target_valid_ || quality_stamp_.isZero() || quality_age < -0.1 || quality_age > 0.5))
      throw std::runtime_error("No fresh stable target; inspect /book_vision/status and debug_image");
    const double age = (now - target_.header.stamp).toSec();
    if (target_.header.frame_id != "base_link" || target_.header.stamp.isZero() || age < -0.1 || age > 1.0 ||
        !std::isfinite(target_.point.x) || !std::isfinite(target_.point.y) || !std::isfinite(target_.point.z))
      throw std::runtime_error("No fresh finite target in base_link");
    if (state_stamp_.isZero() || (now - state_stamp_).toSec() > 0.7)
      throw std::runtime_error("No initialized bridge state; call /book_arm/initialize first");
    if ((!odom_stamp_.isZero() && (now - odom_stamp_).toSec() < 0.7 && base_moving_) ||
        (require_odom_ && (odom_stamp_.isZero() || (now - odom_stamp_).toSec() > 0.7)))
      throw std::runtime_error("Base must be stopped with fresh odometry");
    return target_;
  }
  planning_scene::PlanningScenePtr getScene()
  {
    if (!scene_client_.waitForExistence(ros::Duration(5))) throw std::runtime_error("MoveIt planning scene unavailable");
    moveit_msgs::GetPlanningScene request;
    using C = moveit_msgs::PlanningSceneComponents;
    request.request.components.components = C::SCENE_SETTINGS | C::ROBOT_STATE | C::ROBOT_STATE_ATTACHED_OBJECTS |
      C::WORLD_OBJECT_GEOMETRY | C::OCTOMAP | C::TRANSFORMS | C::ALLOWED_COLLISION_MATRIX | C::LINK_PADDING_AND_SCALING;
    if (!scene_client_.call(request)) throw std::runtime_error("Cannot fetch planning scene");
    planning_scene::PlanningScenePtr scene(new planning_scene::PlanningScene(arm_.getRobotModel()));
    scene->setPlanningSceneMsg(request.response.scene);
    return scene;
  }
  void checkState(const moveit::core::RobotState& state, const planning_scene::PlanningScenePtr& scene)
  {
    const auto* group = state.getJointModelGroup("line_arm");
    std::vector<double> values; state.copyJointGroupPositions(group, values);
    for (std::size_t i = 0; i < values.size(); ++i)
      if (!std::isfinite(values[i]) || std::abs(values[i]) > 89.0 * std::acos(-1.0) / 180.0 + 1e-8)
        throw std::runtime_error("IK exceeds bridge bounds: " + group->getVariableNames()[i]);
    if (!state.satisfiesBounds(group)) throw std::runtime_error("IK violates model joint bounds");
    collision_detection::CollisionRequest request;
    collision_detection::CollisionResult result;
    request.group_name = "line_arm"; request.contacts = true; request.max_contacts = 10;
    scene->checkCollision(request, result, state);
    if (result.collision)
    {
      std::string message = "IK collision";
      for (const auto& contact : result.contacts) message += " [" + contact.first.first + "," + contact.first.second + "]";
      throw std::runtime_error(message);
    }
  }
  moveit_msgs::RobotTrajectory retime(const std::vector<moveit::core::RobotState>& states)
  {
    robot_trajectory::RobotTrajectory trajectory(arm_.getRobotModel(), "line_arm");
    for (const auto& state : states) trajectory.addSuffixWayPoint(state, 0.0);
    trajectory_processing::IterativeParabolicTimeParameterization timing;
    if (!timing.computeTimeStamps(trajectory, velocity_, acceleration_))
      throw std::runtime_error("Cartesian time parameterization failed");
    moveit_msgs::RobotTrajectory message; trajectory.getRobotTrajectoryMsg(message);
    serialTiming(message); return message;
  }
  void serialTiming(moveit_msgs::RobotTrajectory& trajectory)
  {
    auto& points = trajectory.joint_trajectory.points;
    if (points.size() < 2) throw std::runtime_error("Trajectory has fewer than two points");
    double interval = 1e9;
    for (std::size_t i = 1; i < points.size(); ++i)
    {
      const double dt = (points[i].time_from_start - points[i - 1].time_from_start).toSec();
      if (dt <= 0) throw std::runtime_error("Non-increasing trajectory time");
      interval = std::min(interval, dt);
    }
    const double scale = std::max(1.0, 0.085 / interval);
    for (auto& point : points)
    {
      point.time_from_start = ros::Duration(point.time_from_start.toSec() * scale);
      for (double& velocity : point.velocities) velocity /= scale;
      for (double& acceleration : point.accelerations) acceleration /= scale * scale;
    }
  }
  bool plan(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    std::unique_lock<std::mutex> operation(operation_mutex_, std::try_to_lock);
    if (!operation.owns_lock()) { response.message = "Pick operation busy"; return true; }
    planned_ = false;
    std::string stage = "snapshot";
    try
    {
      const auto target = snapshot();
      auto current = arm_.getCurrentState(5.0);
      if (!current) throw std::runtime_error("MoveIt current state unavailable");
      const auto* group = current->getJointModelGroup("line_arm");
      const Eigen::Vector3d grasp(target.point.x + offset_x_, target.point.y + offset_y_,
                                  target.point.z + offset_);
      const Eigen::Vector3d above = grasp + Eigen::Vector3d(0, 0, approach_);
      ROS_INFO_STREAM("PICK_PLAN_INPUT target_stamp=" << target.header.stamp << " grasp=" << grasp.transpose()
                      << " above=" << above.transpose() << " group=" << group->getName()
                      << " variables=" << group->getVariableCount() << " downward=" << enforce_downward_);
      stage = "above_ik";
      const auto scene = getScene();
      moveit::core::RobotState goal(*current);
      bool found = false;
      int numerical_failures = 0, state_rejections = 0;
      std::string last_rejection;
      for (int retry = 0; retry < 5 && !found; ++retry)
      {
        if (retry) goal.setToRandomPositions(group);
        const bool solved = enforce_downward_
          ? downwardIK(goal, group, above)
          : positionIK(goal, group, above);
        if (!solved) { ++numerical_failures; continue; }
        try { checkState(goal, scene); found = true; }
        catch (const std::exception& error) { ++state_rejections; last_rejection = error.what(); }
      }
      if (!found)
      {
        std::ostringstream detail;
        double residual = 0.0;
        Eigen::Vector3d nearest = above;
        if (numerical_failures > 0)
        {
          moveit::core::RobotState probe(*current);
          positionIKReport(probe, group, above, residual, nearest, 24);
          const double target_r = radialDistance(above, *current, group);
          const double nearest_r = radialDistance(nearest, *current, group);
          const long inward_mm = std::lround((target_r - nearest_r) * 1000.0);
          const long higher_mm = std::lround((nearest.z() - above.z()) * 1000.0);
          detail << "Above point out of reach by " << std::lround(residual * 1000.0) << " mm"
                 << " (target r=" << std::lround(target_r * 1000.0) << " mm, z="
                 << std::lround(above.z() * 1000.0) << " mm; nearest reachable r="
                 << std::lround(nearest_r * 1000.0) << " mm, z="
                 << std::lround(nearest.z() * 1000.0) << " mm). Move the target about "
                 << inward_mm << " mm closer to the arm, or " << higher_mm << " mm higher.";
        }
        if (state_rejections > 0)
          detail << (numerical_failures > 0 ? " " : "") << "Also " << state_rejections
                 << " IK solution(s) rejected: " << last_rejection;
        ROS_WARN_STREAM("PICK_ABOVE_FAILED xyz=" << above.transpose() << " ik_failed=" << numerical_failures
                        << " state_rejected=" << state_rejections << " residual_m=" << residual
                        << " last_rejection=" << last_rejection);
        throw std::runtime_error(detail.str());
      }
      std::vector<double> joints; goal.copyJointGroupPositions(group, joints);
      stage = "approach_path";
      arm_.setStartState(*current);
      if (!arm_.setJointValueTarget(joints) || arm_.plan(approach_plan_) != moveit::planning_interface::MoveItErrorCode::SUCCESS)
        throw std::runtime_error("MoveIt approach planning failed");
      serialTiming(approach_plan_.trajectory_);
      // Use the exact final state returned by MoveIt as the next stage's start.
      robot_trajectory::RobotTrajectory approach_trajectory(arm_.getRobotModel(), "line_arm");
      approach_trajectory.setRobotTrajectoryMsg(*current, approach_plan_.trajectory_);
      moveit::core::RobotState at_above(approach_trajectory.getLastWayPoint());
      std::vector<moveit::core::RobotState> descent{at_above};
      const Eigen::Vector3d start = at_above.getGlobalLinkTransform("tool_tcp").translation();
      const int count = std::max(2, static_cast<int>(std::ceil((grasp - start).norm() / step_)));
      stage = "descent_ik";
      for (int i = 1; i <= count; ++i)
      {
        const Eigen::Vector3d point = start + (grasp - start) * (static_cast<double>(i) / count);
        moveit::core::RobotState next(descent.back());
        const bool solved = enforce_downward_
          ? downwardIK(next, group, point, 1)
          : positionIK(next, group, point, 1);
        if (!solved)
        {
          double residual = 0.0;
          Eigen::Vector3d nearest = point;
          moveit::core::RobotState probe(descent.back());
          positionIKReport(probe, group, point, residual, nearest, 8);
          std::ostringstream message;
          message << (enforce_downward_ ? "Downward" : "Position-only")
                  << " Cartesian IK incomplete at step " << i << '/' << count
                  << " (z=" << std::lround(point.z() * 1000.0) << " mm), "
                  << std::lround(residual * 1000.0) << " mm short of that step";
          ROS_WARN_STREAM("PICK_DESCENT_FAILED step=" << i << '/' << count << " xyz=" << point.transpose()
                          << " residual_m=" << residual
                          << " reason=IK_NOT_CONVERGED_FROM_PREVIOUS_STATE");
          throw std::runtime_error(message.str());
        }
        try { checkState(next, scene); }
        catch (const std::exception& error)
        {
          ROS_WARN_STREAM("PICK_DESCENT_FAILED step=" << i << '/' << count << " xyz=" << point.transpose()
                          << " reason=" << error.what());
          throw;
        }
        std::vector<double> previous, values;
        descent.back().copyJointGroupPositions(group, previous); next.copyJointGroupPositions(group, values);
        for (std::size_t j = 0; j < values.size(); ++j)
          if (std::abs(values[j] - previous[j]) > 0.15) throw std::runtime_error("Cartesian joint discontinuity");
        descent.push_back(next);
      }
      stage = "trajectory_timing";
      descend_plan_.trajectory_ = retime(descent);
      moveit::core::robotStateToRobotStateMsg(descent.front(), descend_plan_.start_state_);
      std::reverse(descent.begin(), descent.end());
      lift_plan_.trajectory_ = retime(descent);
      moveit::core::robotStateToRobotStateMsg(descent.front(), lift_plan_.start_state_);
      current->copyJointGroupPositions(group, start_joints_);
      locked_target_ = target; planned_stamp_ = ros::Time::now(); planned_ = true;
      moveit_msgs::DisplayTrajectory display;
      display.model_id = arm_.getRobotModel()->getName(); display.trajectory_start = approach_plan_.start_state_;
      display.trajectory = {approach_plan_.trajectory_, descend_plan_.trajectory_, lift_plan_.trajectory_};
      preview_.publish(display);
      geometry_msgs::PoseArray poses; poses.header.frame_id = "base_link"; poses.header.stamp = planned_stamp_;
      for (const auto& point : {above, grasp})
      { geometry_msgs::Pose pose; pose.position.x = point.x(); pose.position.y = point.y(); pose.position.z = point.z(); pose.orientation.w = 1; poses.poses.push_back(pose); }
      poses_.publish(poses);
      response.success = true;
      response.message = enforce_downward_
        ? "Approach, downward descent and reverse lift planned; no motion sent"
        : "Approach, position-only descent and reverse lift planned; no motion sent";
      publishStatus(enforce_downward_
        ? "PLANNED: downward target locked; preview /book_pick/display_trajectory"
        : "PLANNED: position-only target locked; preview /book_pick/display_trajectory");
    }
    catch (const std::exception& error)
    {
      response.message = error.what();
      ROS_WARN_STREAM("PICK_PLAN_FAILED stage=" << stage << " reason=" << response.message);
      publishStatus("PLAN_FAILED: " + response.message);
    }
    return true;
  }
  // Read-only reachability report: never plans, never moves. Check a placement
  // with this before committing to /book_pick/plan.
  bool reach(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    try
    {
      const auto target = snapshot();
      auto current = arm_.getCurrentState(5.0);
      if (!current) throw std::runtime_error("MoveIt current state unavailable");
      const auto* group = current->getJointModelGroup("line_arm");
      const Eigen::Vector3d grasp(target.point.x + offset_x_, target.point.y + offset_y_,
                                  target.point.z + offset_);
      const Eigen::Vector3d above = grasp + Eigen::Vector3d(0, 0, approach_);
      double residual_above = 0.0, residual_grasp = 0.0;
      Eigen::Vector3d nearest_above = above, nearest_grasp = grasp;
      moveit::core::RobotState probe_above(*current), probe_grasp(*current);
      const bool ok_above = positionIKReport(probe_above, group, above, residual_above, nearest_above, 16);
      const bool ok_grasp = positionIKReport(probe_grasp, group, grasp, residual_grasp, nearest_grasp, 16);
      std::ostringstream message;
      message << "r=" << std::lround(radialDistance(grasp, *current, group) * 1000.0) << " mm, z="
              << std::lround(grasp.z() * 1000.0) << " mm; above ";
      if (ok_above) message << "OK"; else message << std::lround(residual_above * 1000.0) << " mm short";
      message << "; grasp ";
      if (ok_grasp) message << "OK"; else message << std::lround(residual_grasp * 1000.0) << " mm short";
      response.success = true;
      response.message = message.str();
      publishStatus("REACH: " + message.str());
    }
    catch (const std::exception& error)
    {
      response.success = false;
      response.message = error.what();
      publishStatus(std::string("REACH_FAILED: ") + error.what());
    }
    return true;
  }
  void commandGripper(bool close)
  {
    std_srvs::SetBool command; command.request.data = close;
    if (!gripper_.call(command) || !command.response.success) throw std::runtime_error("Gripper command failed");
  }
  void move(const moveit::planning_interface::MoveGroupInterface::Plan& plan, const std::string& stage)
  {
    publishStatus(stage);
    if (arm_.execute(plan) != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      throw std::runtime_error(stage + " failed; stopped at the current stage");
  }
  bool execute(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    std::unique_lock<std::mutex> operation(operation_mutex_, std::try_to_lock);
    if (!operation.owns_lock()) { response.message = "Pick operation busy"; return true; }
    try
    {
      if (!allow_execution_) throw std::runtime_error("Restart book_visual_pick21.launch with allow_execution:=true to execute");
      if (!planned_ || (ros::Time::now() - planned_stamp_).toSec() > lifetime_)
        throw std::runtime_error("No unexpired plan; call /book_pick/plan");
      bool dry_run = true;
      if (!nh_.getParam("/book_arm_hardware/dry_run", dry_run) || dry_run)
        throw std::runtime_error("Real execution requires the existing initialized real bridge");
      const auto latest = snapshot();
      if (std::hypot(latest.point.x - locked_target_.point.x, latest.point.y - locked_target_.point.y) > 0.02 ||
          std::abs(latest.point.z - locked_target_.point.z) > 0.02)
        throw std::runtime_error("Target moved; plan again");
      auto current = arm_.getCurrentState(3.0);
      if (!current) throw std::runtime_error("No current state");
      std::vector<double> joints; current->copyJointGroupPositions("line_arm", joints);
      if (joints.size() != start_joints_.size()) throw std::runtime_error("Joint state size changed");
      for (std::size_t j = 0; j < joints.size(); ++j)
        if (std::abs(joints[j] - start_joints_[j]) > 0.05) throw std::runtime_error("Arm start changed; plan again");
      planned_ = false;
      commandGripper(false);
      move(approach_plan_, "APPROACH");
      move(descend_plan_, "DESCEND");
      publishStatus("CLOSE_GRIPPER"); commandGripper(true);
      move(lift_plan_, "LIFT");
      response.success = true;
      response.message = "Command sequence complete; no grasp-force/object-in-hand feedback is available";
      publishStatus("DONE_COMMANDS: inspect whether the object was actually grasped");
    }
    catch (const std::exception& error) { planned_ = false; response.message = error.what(); publishStatus("EXECUTION_FAILED: " + response.message); }
    return true;
  }
  ros::NodeHandle nh_, pnh_;
  moveit::planning_interface::MoveGroupInterface arm_;
  ros::Subscriber target_sub_, quality_sub_, state_sub_, odom_sub_;
  ros::Publisher preview_, poses_, status_;
  ros::ServiceClient gripper_, scene_client_;
  ros::ServiceServer plan_service_, execute_service_, reach_service_;
  std::mutex data_mutex_, operation_mutex_;
  std::string target_topic_;
  geometry_msgs::PointStamped target_, locked_target_;
  ros::Time state_stamp_, odom_stamp_, planned_stamp_, quality_stamp_;
  bool base_moving_ = false, planned_ = false, allow_execution_, require_odom_, enforce_downward_;
  bool target_valid_ = false, require_stable_target_;
  double approach_, offset_, offset_x_, offset_y_, step_, lifetime_, velocity_, acceleration_;
  std::vector<double> start_joints_;
  moveit::planning_interface::MoveGroupInterface::Plan approach_plan_, descend_plan_, lift_plan_;
};
int main(int argc, char** argv)
{
  ros::init(argc, argv, "visual_pick");
  ros::AsyncSpinner spinner(3); spinner.start();
  try { VisualPick node; ros::waitForShutdown(); }
  catch (const std::exception& error) { ROS_FATAL("%s", error.what()); return 1; }
  return 0;
}
