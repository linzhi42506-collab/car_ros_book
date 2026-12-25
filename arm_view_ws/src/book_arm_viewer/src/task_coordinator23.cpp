#include <ros/ros.h>
#include <ros/master.h>
#include <actionlib/client/simple_action_client.h>
#include <move_base_msgs/MoveBaseAction.h>
#include <moveit_msgs/ExecuteTrajectoryAction.h>
#include <moveit/planning_interface/planning_interface.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/JointState.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>
#include <std_srvs/SetBool.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <algorithm>
#include <atomic>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

class TaskCoordinator
{
  enum class State { IDLE, PREPARING, TRANSPORT, NAVIGATING, WAIT_STOP,
    OBSERVING, WAIT_TARGET, SEARCHING, PLANNING_PICK, EXECUTING_PICK, DONE_COMMANDS, FAILED };
  struct Config
  {
    double x, y, yaw, nav_timeout, stop_timeout, stop_duration, target_timeout;
    double target_age, target_radius, stable_duration, arm_timeout;
    std::vector<double> transport, observe;
    // Optional search: when the observation pose sees nothing, visit these
    // poses in order. Empty list keeps the original "wait and fail" behaviour.
    std::vector<std::vector<double>> search;
    double search_timeout = 5.0;
    // In-place look-around: rotate the base by these yaw offsets (degrees)
    // around the heading measured on arrival, looking for the target again.
    std::vector<double> search_yaw;
    double search_step_timeout = 20.0, search_total_timeout = 90.0, search_look = 5.0;
    bool search_return_on_fail = true;
  };
  using NavClient = actionlib::SimpleActionClient<move_base_msgs::MoveBaseAction>;
  using ArmClient = actionlib::SimpleActionClient<moveit_msgs::ExecuteTrajectoryAction>;
public:
  TaskCoordinator() : pnh_("~"), listener_(tf_), nav_("/move_base", true),
    arm_execution_("/execute_trajectory", true)
  {
    pnh_.param("allow_execution", allow_execution_, false);
    pnh_.param("require_real_bridge", require_real_bridge_, true);
    pnh_.param("source_target_topic", source_topic_, std::string("/book_vision/target_base"));
    if (nh_.resolveName(source_topic_) == "/book_task/target_base")
      throw std::runtime_error("Source target must differ from the gated target topic");
    status_pub_ = nh_.advertise<std_msgs::String>("/book_task/status", 20, true);
    target_pub_ = nh_.advertise<geometry_msgs::PointStamped>("/book_task/target_base", 1);
    odom_sub_ = nh_.subscribe("/odom", 1, &TaskCoordinator::odomCallback, this);
    joints_sub_ = nh_.subscribe("/book_arm/estimated_joint_states", 1, &TaskCoordinator::jointsCallback, this);
    target_sub_ = nh_.subscribe(source_topic_, 1, &TaskCoordinator::targetCallback, this);
    hold_client_ = nh_.serviceClient<std_srvs::SetBool>("/book_base/hold");
    plan_client_ = nh_.serviceClient<std_srvs::Trigger>("/book_pick/plan");
    execute_client_ = nh_.serviceClient<std_srvs::Trigger>("/book_pick/execute");
    start_srv_ = nh_.advertiseService("/book_task/start", &TaskCoordinator::start, this);
    stop_srv_ = nh_.advertiseService("/book_task/request_stop", &TaskCoordinator::requestStop, this);
    station_srv_ = nh_.advertiseService("/book_task/record_station", &TaskCoordinator::recordStation, this);
    transport_srv_ = nh_.advertiseService("/book_task/record_transport", &TaskCoordinator::recordTransport, this);
    observe_srv_ = nh_.advertiseService("/book_task/record_observe", &TaskCoordinator::recordObserve, this);
    transition(State::IDLE, "Ready; startup sends no navigation or arm goal");
  }
  ~TaskCoordinator()
  {
    stop_requested_ = true;
    if (worker_.joinable()) worker_.join();
  }
private:
  static const char* name(State state)
  {
    switch (state) {
      case State::IDLE: return "IDLE";
      case State::PREPARING: return "PREPARING";
      case State::TRANSPORT: return "TRANSPORT";
      case State::NAVIGATING: return "NAVIGATING";
      case State::WAIT_STOP: return "WAIT_STOP";
      case State::OBSERVING: return "OBSERVING";
      case State::WAIT_TARGET: return "WAIT_TARGET";
      case State::SEARCHING: return "SEARCHING";
      case State::PLANNING_PICK: return "PLANNING_PICK";
      case State::EXECUTING_PICK: return "EXECUTING_PICK";
      case State::DONE_COMMANDS: return "DONE_COMMANDS";
      default: return "FAILED";
    }
  }
  void transition(State state, const std::string& detail)
  {
    std_msgs::String message; message.data = std::string(name(state)) + ": " + detail;
    status_pub_.publish(message); ROS_INFO("%s", message.data.c_str());
  }
  void checkpoint() const
  {
    if (!ros::ok() || stop_requested_) throw std::runtime_error("Stop requested; no next task stage");
  }
  bool fresh(ros::Time stamp, double limit) const
  {
    const double age = (ros::Time::now() - stamp).toSec();
    return !stamp.isZero() && age >= -0.1 && age <= limit;
  }
  void odomCallback(const nav_msgs::OdometryConstPtr& message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    odom_stamp_ = message->header.stamp;
    const auto& v = message->twist.twist;
    stopped_ = std::isfinite(v.linear.x) && std::isfinite(v.linear.y) && std::isfinite(v.angular.z)
      && std::hypot(v.linear.x, v.linear.y) <= 0.02 && std::abs(v.angular.z) <= 0.04;
  }
  void jointsCallback(const sensor_msgs::JointStateConstPtr& message)
  { std::lock_guard<std::mutex> lock(data_mutex_); joints_ = *message; }
  void targetCallback(const geometry_msgs::PointStampedConstPtr& message)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    target_ = *message;
    if (!relay_enabled_ || !stopped_ || !fresh(odom_stamp_, 0.7) ||
        message->header.stamp < target_after_ || !validTarget(*message, relay_age_)) return;
    if (distance(message->point, anchor_) <= relay_radius_) target_pub_.publish(*message);
    // Preserve the camera timestamp; never make an old detection look new.
  }
  bool validTarget(const geometry_msgs::PointStamped& point, double age) const
  {
    return point.header.frame_id == "base_link" && fresh(point.header.stamp, age)
      && std::isfinite(point.point.x) && std::isfinite(point.point.y) && std::isfinite(point.point.z);
  }
  static double distance(const geometry_msgs::Point& a, const geometry_msgs::Point& b)
  { return std::sqrt(std::pow(a.x-b.x, 2) + std::pow(a.y-b.y, 2) + std::pow(a.z-b.z, 2)); }
  void requireStopped()
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!stopped_ || !fresh(odom_stamp_, 0.7))
      throw std::runtime_error("Need fresh stopped /odom");
  }
  void holdBase(bool held)
  {
    std_srvs::SetBool service; service.request.data = held;
    if (!hold_client_.call(service) || !service.response.success)
      throw std::runtime_error("Velocity gate /book_base/hold unavailable");
  }
  void checkVelocityWiring()
  {
    XmlRpc::XmlRpcValue args, result, payload;
    args[0] = ros::this_node::getName();
    if (!ros::master::execute("getSystemState", args, result, payload, false))
      throw std::runtime_error("Cannot inspect velocity publishers");
    std::vector<std::string> publishers;
    for (int i = 0; i < payload[0].size(); ++i)
      if (std::string(payload[0][i][0]) == "/cmd_vel")
        for (int j = 0; j < payload[0][i][1].size(); ++j)
          publishers.push_back(std::string(payload[0][i][1][j]));
    if (publishers.size() != 1 || publishers[0] != "/book_base_gate")
      throw std::runtime_error("/cmd_vel must have only /book_base_gate; restart navigation with book_navigation23.launch");
    bool move_base_on_input = false;
    for (int i = 0; i < payload[0].size(); ++i)
      if (std::string(payload[0][i][0]) == "/book_navigation/cmd_vel")
        for (int j = 0; j < payload[0][i][1].size(); ++j)
          if (std::string(payload[0][i][1][j]) == "/move_base") move_base_on_input = true;
    if (!move_base_on_input) throw std::runtime_error("move_base must publish /book_navigation/cmd_vel");
  }
  std::vector<double> currentDegrees()
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (!fresh(joints_.header.stamp, 0.7) || joints_.name.size() != joints_.position.size())
      throw std::runtime_error("Initialize the bridge; need fresh estimated joint states");
    std::vector<double> values;
    for (const std::string& joint : joint_names_) {
      bool found = false;
      for (std::size_t i = 0; i < joints_.name.size(); ++i)
        if (joint == joints_.name[i]) {
          const double value = joints_.position[i] * 180.0 / std::acos(-1.0);
          if (!std::isfinite(value) || std::abs(value) > 89.0) throw std::runtime_error("Recorded joint outside bridge limits");
          values.push_back(value); found = true; break;
        }
      if (!found) throw std::runtime_error("Missing estimated joint: " + joint);
    }
    return values;
  }
  bool recordStation(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    try {
      if (busy_) throw std::runtime_error("Task busy; cannot change station");
      requireStopped();
      const auto pose = tf_.lookupTransform("map", "base_footprint", ros::Time(0), ros::Duration(1));
      if (!fresh(pose.header.stamp, 1.0)) throw std::runtime_error("No fresh map to base transform; localize first");
      pnh_.setParam("config/station/x", pose.transform.translation.x);
      pnh_.setParam("config/station/y", pose.transform.translation.y);
      pnh_.setParam("config/station/yaw_deg", tf2::getYaw(pose.transform.rotation) * 180.0 / std::acos(-1.0));
      pnh_.setParam("config/station/configured", true);
      response.success = true; response.message = "Recorded current map pose; save config with rosparam dump";
    } catch (const std::exception& error) { response.message = error.what(); }
    return true;
  }
  bool recordArm(const std::string& key, std_srvs::Trigger::Response& response)
  {
    try {
      if (busy_) throw std::runtime_error("Task busy; cannot change arm pose");
      requireStopped();
      pnh_.setParam("config/" + key + "/joints_deg", currentDegrees());
      pnh_.setParam("config/" + key + "/configured", true);
      response.success = true; response.message = "Recorded estimated arm pose (not encoder measurement); save with rosparam dump";
    } catch (const std::exception& error) { response.message = error.what(); }
    return true;
  }
  bool recordTransport(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  { return recordArm("transport", response); }
  bool recordObserve(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  { return recordArm("observe", response); }
  Config readConfig()
  {
    Config c;
    for (const auto& key : {"station", "transport", "observe"}) {
      bool configured = false; pnh_.getParam(std::string("config/") + key + "/configured", configured);
      if (!configured) throw std::runtime_error(std::string("Record ") + key + " before starting a task");
    }
    auto number = [this](const std::string& key, double& value) {
      if (!pnh_.getParam("config/" + key, value) || !std::isfinite(value))
        throw std::runtime_error("Missing/invalid config: " + key);
    };
    number("station/x", c.x); number("station/y", c.y); number("station/yaw_deg", c.yaw);
    number("navigation_timeout_s", c.nav_timeout); number("stop_timeout_s", c.stop_timeout);
    number("stop_duration_s", c.stop_duration); number("target_timeout_s", c.target_timeout);
    number("target_max_age_s", c.target_age); number("target_stability_radius_m", c.target_radius);
    number("target_stability_s", c.stable_duration); number("arm_timeout_s", c.arm_timeout);
    for (double value : {c.nav_timeout, c.stop_timeout, c.stop_duration, c.target_timeout,
                        c.target_age, c.target_radius, c.stable_duration, c.arm_timeout})
      if (value <= 0) throw std::runtime_error("Timeouts and stability limits must be positive");
    if (c.target_age > 1.0 || c.target_radius > 0.02)
      throw std::runtime_error("Target limits must also satisfy lesson21 freshness/drift limits");
    if (!pnh_.getParam("config/transport/joints_deg", c.transport) ||
        !pnh_.getParam("config/observe/joints_deg", c.observe)) throw std::runtime_error("Missing arm poses");
    for (const auto& pose : {c.transport, c.observe}) {
      if (pose.size() != 5) throw std::runtime_error("Arm pose must contain five model joints");
      for (double value : pose)
        if (!std::isfinite(value) || std::abs(value) > 89.0) throw std::runtime_error("Arm pose outside +/-89 degrees");
    }
    pnh_.param("config/search_timeout_s", c.search_timeout, 5.0);
    if (!std::isfinite(c.search_timeout) || c.search_timeout <= 0 || c.search_timeout > 60)
      throw std::runtime_error("Invalid config: search_timeout_s");
    XmlRpc::XmlRpcValue list;
    if (pnh_.getParam("config/search_poses", list) && list.getType() == XmlRpc::XmlRpcValue::TypeArray) {
      for (int i = 0; i < list.size(); ++i) {
        XmlRpc::XmlRpcValue& row = list[i];
        if (row.getType() != XmlRpc::XmlRpcValue::TypeArray || row.size() != 5)
          throw std::runtime_error("Each search pose needs five joint angles");
        std::vector<double> pose;
        for (int j = 0; j < 5; ++j) {
          const double value = (row[j].getType() == XmlRpc::XmlRpcValue::TypeInt)
            ? static_cast<double>(static_cast<int>(row[j])) : static_cast<double>(row[j]);
          if (!std::isfinite(value) || std::abs(value) > 89.0)
            throw std::runtime_error("Search pose outside +/-89 degrees");
          pose.push_back(value);
        }
        c.search.push_back(pose);
      }
    }
    pnh_.param("config/search_step_timeout_s", c.search_step_timeout, 20.0);
    pnh_.param("config/search_total_timeout_s", c.search_total_timeout, 90.0);
    pnh_.param("config/search_look_s", c.search_look, 5.0);
    pnh_.param("config/search_return_on_fail", c.search_return_on_fail, true);
    if (!std::isfinite(c.search_step_timeout) || c.search_step_timeout <= 0 || c.search_step_timeout > 120 ||
        !std::isfinite(c.search_total_timeout) || c.search_total_timeout <= 0 || c.search_total_timeout > 600 ||
        !std::isfinite(c.search_look) || c.search_look <= 0 || c.search_look > 60)
      throw std::runtime_error("Invalid search timing parameters");
    XmlRpc::XmlRpcValue yaw_list;
    if (pnh_.getParam("config/search_yaw_offsets_deg", yaw_list) &&
        yaw_list.getType() == XmlRpc::XmlRpcValue::TypeArray) {
      if (yaw_list.size() > 8) throw std::runtime_error("At most eight search yaw offsets");
      for (int i = 0; i < yaw_list.size(); ++i) {
        const double value = (yaw_list[i].getType() == XmlRpc::XmlRpcValue::TypeInt)
          ? static_cast<double>(static_cast<int>(yaw_list[i])) : static_cast<double>(yaw_list[i]);
        if (!std::isfinite(value) || std::abs(value) > 60.0)
          throw std::runtime_error("Search yaw offset outside +/-60 degrees");
        c.search_yaw.push_back(value);
      }
    }
    return c;
  }
  bool start(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    try {
      if (!allow_execution_) throw std::runtime_error("Restart book_task23.launch with allow_execution:=true");
      if (busy_) throw std::runtime_error("Task already running");
      const Config config = readConfig();
      if (worker_.joinable()) worker_.join();
      stop_requested_ = false; busy_ = true;
      worker_ = std::thread(&TaskCoordinator::run, this, config);
      response.success = true;
      response.message = "Task accepted, not completed; follow /book_task/status";
    } catch (const std::exception& error) { response.message = error.what(); }
    return true;
  }
  bool requestStop(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& response)
  {
    stop_requested_ = true; response.success = true;
    response.message = "Stop requested. Navigation/arm Action is canceled by worker; a running pick service must return before this task ends";
    return true;
  }
  void waitStopped(const Config& config)
  {
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(config.stop_timeout);
    ros::WallTime since;
    while (ros::WallTime::now() < deadline) {
      checkpoint();
      bool stopped;
      { std::lock_guard<std::mutex> lock(data_mutex_); stopped = stopped_ && fresh(odom_stamp_, 0.7); }
      if (stopped) {
        if (since.isZero()) since = ros::WallTime::now();
        if ((ros::WallTime::now() - since).toSec() >= config.stop_duration) return;
      } else since = ros::WallTime();
      ros::WallDuration(0.05).sleep();
    }
    throw std::runtime_error("Base did not remain stopped with fresh odometry");
  }
  void moveArm(const std::vector<double>& degrees, const Config& config)
  {
    checkpoint(); requireStopped();
    const auto current = currentDegrees();
    bool already_there = true;
    for (std::size_t i = 0; i < degrees.size(); ++i)
      if (std::abs(current[i] - degrees[i]) > 0.05) already_there = false;
    if (already_there) return;  // A zero-distance plan may have zero duration.
    if (!arm_) arm_.reset(new moveit::planning_interface::MoveGroupInterface("line_arm"));
    if (!arm_->getCurrentState(3.0)) throw std::runtime_error("MoveIt current state unavailable");
    std::map<std::string, double> goal;
    for (std::size_t i = 0; i < degrees.size(); ++i) goal[joint_names_[i]] = degrees[i] * std::acos(-1.0) / 180.0;
    arm_->setStartStateToCurrentState(); arm_->setPlanningTime(8.0);
    arm_->setMaxVelocityScalingFactor(0.25); arm_->setMaxAccelerationScalingFactor(0.25);
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (!arm_->setJointValueTarget(goal) || arm_->plan(plan) != moveit::planning_interface::MoveItErrorCode::SUCCESS)
      throw std::runtime_error("Transport/observation pose planning failed");
    // The serial bridge needs at least 85 ms between successive trajectory points.
    auto& points = plan.trajectory_.joint_trajectory.points;
    if (points.empty() || points.back().time_from_start.toSec() <= 0)
      throw std::runtime_error("Arm trajectory has no positive duration");
    double scale = 1.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
      const double dt = (points[i].time_from_start - points[i-1].time_from_start).toSec();
      if (dt <= 0) throw std::runtime_error("Invalid arm trajectory timing");
      scale = std::max(scale, 0.085 / dt);
    }
    scale = std::max(scale, 0.15 / points.back().time_from_start.toSec());
    for (auto& point : points) {
      point.time_from_start = ros::Duration(point.time_from_start.toSec() * scale);
      for (double& value : point.velocities) value /= scale;
      for (double& value : point.accelerations) value /= scale * scale;
    }
    checkpoint(); requireStopped();
    moveit_msgs::ExecuteTrajectoryGoal request; request.trajectory = plan.trajectory_;
    arm_execution_.sendGoal(request);
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(config.arm_timeout);
    try {
      while (!arm_execution_.getState().isDone()) {
        checkpoint(); requireStopped();
        if (ros::WallTime::now() > deadline) throw std::runtime_error("Arm Action timed out");
        ros::WallDuration(0.05).sleep();
      }
      if (arm_execution_.getState() != actionlib::SimpleClientGoalState::SUCCEEDED ||
          !arm_execution_.getResult() || arm_execution_.getResult()->error_code.val != moveit_msgs::MoveItErrorCodes::SUCCESS)
        throw std::runtime_error("Arm Action failed: " + arm_execution_.getState().toString());
    } catch (...) { arm_execution_.cancelGoal(); throw; }
  }
  void navigateTo(double x, double y, double yaw_rad, double timeout, const Config&)
  {
    checkpoint();
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = "map"; goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = x; goal.target_pose.pose.position.y = y;
    const double half = yaw_rad * 0.5;
    goal.target_pose.pose.orientation.z = std::sin(half); goal.target_pose.pose.orientation.w = std::cos(half);
    holdBase(false);
    nav_.sendGoal(goal);
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(timeout);
    try {
      while (!nav_.getState().isDone()) {
        checkpoint();
        if (ros::WallTime::now() > deadline) throw std::runtime_error("Navigation timed out");
        ros::WallDuration(0.05).sleep();
      }
      if (nav_.getState() != actionlib::SimpleClientGoalState::SUCCEEDED)
        throw std::runtime_error("Navigation failed: " + nav_.getState().toString());
      holdBase(true);
    } catch (...) { nav_.cancelGoal(); holdBase(true); throw; }
  }
  void navigate(const Config& config)
  {
    navigateTo(config.x, config.y, config.yaw * std::acos(-1.0) / 180.0, config.nav_timeout, config);
  }
  // In-place look-around: same position, new heading. move_base stays the only
  // velocity publisher, so the gate and the costmaps keep working unchanged.
  void rotateTo(double x, double y, double yaw_rad, double timeout, const Config& config)
  {
    navigateTo(x, y, yaw_rad, timeout, config);
  }
  bool waitTargetOnce(const Config& config, double timeout)
  {
    try { waitTarget(config, timeout); return true; }
    catch (const std::exception&) { return false; }
  }
  void waitTarget(const Config& config, double timeout)
  {
    const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(timeout);
    const ros::Time after = ros::Time::now();
    ros::WallTime stable_since;
    ros::Time previous_stamp;
    geometry_msgs::Point anchor;
    int samples = 0;
    while (ros::WallTime::now() < deadline) {
      checkpoint(); requireStopped();
      geometry_msgs::PointStamped target;
      { std::lock_guard<std::mutex> lock(data_mutex_); target = target_; }
      if (!validTarget(target, config.target_age) || target.header.stamp <= after) {
        stable_since = ros::WallTime(); samples = 0;
      } else if (target.header.stamp > previous_stamp) {
        previous_stamp = target.header.stamp;
        if (stable_since.isZero() || distance(target.point, anchor) > config.target_radius) {
          stable_since = ros::WallTime::now(); anchor = target.point; samples = 0;
        }
        ++samples;
        if (samples >= 3 && (ros::WallTime::now() - stable_since).toSec() >= config.stable_duration) {
          std::lock_guard<std::mutex> lock(data_mutex_);
          anchor_ = anchor; target_after_ = after; relay_radius_ = config.target_radius; relay_age_ = config.target_age;
          relay_enabled_ = true; target_pub_.publish(target);
          return;
        }
      }
      ros::WallDuration(0.05).sleep();
    }
    throw std::runtime_error("No fresh stable target after stopping and observing for " +
                             std::to_string(timeout) + " s");
  }
  void pickService(ros::ServiceClient& client)
  {
    checkpoint(); requireStopped();
    std_srvs::Trigger service;
    // ROS1 services have no built-in cancellation/deadline. Never retry an uncertain execution.
    if (!client.call(service)) throw std::runtime_error("Pick service transport failed; inspect pick status before retrying");
    if (!service.response.success) throw std::runtime_error(service.response.message);
    checkpoint(); requireStopped();
  }
  void run(Config config)
  {
    try {
      transition(State::PREPARING, "Checking wiring, bridge and services");
      if (!hold_client_.waitForExistence(ros::Duration(3))) throw std::runtime_error("Start book_navigation23.launch first");
      holdBase(true); checkVelocityWiring(); waitStopped(config); checkpoint();
      bool dry_run = true;
      if (!nh_.getParam("/book_arm_hardware/dry_run", dry_run) || (require_real_bridge_ && dry_run))
        throw std::runtime_error("Task requires the initialized real arm bridge");
      currentDegrees();
      bool allow = false, require_odom = false; std::string target_topic;
      nh_.getParam("/visual_pick/allow_execution", allow); nh_.getParam("/visual_pick/require_odom", require_odom);
      nh_.getParam("/visual_pick/target_topic", target_topic);
      if (!allow || !require_odom || target_topic != "/book_task/target_base")
        throw std::runtime_error("Start the lesson23 pick instance: execution enabled, require_odom=true, gated target topic");
      if (!plan_client_.waitForExistence(ros::Duration(3)) || !execute_client_.waitForExistence(ros::Duration(3)) ||
          !nav_.waitForServer(ros::Duration(3)) || !arm_execution_.waitForServer(ros::Duration(3)))
        throw std::runtime_error("Navigation, MoveIt or pick interface unavailable");
      const auto pose = tf_.lookupTransform("map", "base_footprint", ros::Time(0), ros::Duration(1));
      if (!fresh(pose.header.stamp, 1.0)) throw std::runtime_error("No fresh map pose; localize first");
      transition(State::TRANSPORT, "Move to the recorded transport pose before navigation");
      moveArm(config.transport, config);
      transition(State::NAVIGATING, "Navigate to the recorded map station"); navigate(config);
      transition(State::WAIT_STOP, "Wait for continuously stopped odometry"); waitStopped(config);
      transition(State::OBSERVING, "Move to the recorded observation pose"); moveArm(config.observe, config);
      transition(State::WAIT_TARGET, "Only accept fresh stable post-observation detections");
      bool located = false;
      std::string last_error;
      try { waitTarget(config, config.target_timeout); located = true; }
      catch (const std::exception& error) { last_error = error.what(); }
      for (std::size_t i = 0; !located && i < config.search.size(); ++i) {
        checkpoint();
        { std::ostringstream text; text << "Search pose " << (i + 1) << '/' << config.search.size();
          transition(State::OBSERVING, text.str()); }
        moveArm(config.search[i], config);
        try { waitTarget(config, config.search_timeout); located = true; }
        catch (const std::exception& error) { last_error = error.what(); }
      }
      if (!located && !config.search_yaw.empty()) {
        const auto pose = tf_.lookupTransform("map", "base_footprint", ros::Time(0), ros::Duration(1));
        if (!fresh(pose.header.stamp, 1.0)) throw std::runtime_error("No fresh map pose before scanning");
        const double x0 = pose.transform.translation.x, y0 = pose.transform.translation.y;
        const double yaw0 = tf2::getYaw(pose.transform.rotation);
        const ros::WallTime total = ros::WallTime::now() + ros::WallDuration(config.search_total_timeout);
        for (double degrees : config.search_yaw) {
          if (ros::WallTime::now() > total) break;
          checkpoint();
          { std::ostringstream text; text << "Rotate " << degrees << " deg and look again";
            transition(State::SEARCHING, text.str()); }
          try {
            rotateTo(x0, y0, yaw0 + degrees * std::acos(-1.0) / 180.0, config.search_step_timeout, config);
            waitStopped(config);
            located = waitTargetOnce(config, config.search_look);
          } catch (const std::exception& error) { last_error = error.what(); }
          if (located) break;
        }
        if (!located && config.search_return_on_fail) {
          try { rotateTo(x0, y0, yaw0, config.search_step_timeout, config); waitStopped(config); }
          catch (const std::exception& error) { ROS_WARN("Return to station heading failed: %s", error.what()); }
        }
      }
      if (!located) {
        std::ostringstream text;
        text << "No target at the observation pose";
        if (!config.search.empty()) text << " or after " << config.search.size() << " search poses";
        if (!config.search_yaw.empty()) text << " or after " << config.search_yaw.size() << " base rotations";
        text << "; last error: " << last_error;
        throw std::runtime_error(text.str());
      }
      transition(State::WAIT_TARGET, "Target located; relaying the gated point");
      const ros::WallTime subscribers_deadline = ros::WallTime::now() + ros::WallDuration(2);
      while (target_pub_.getNumSubscribers() == 0 && ros::WallTime::now() < subscribers_deadline) {
        checkpoint(); ros::WallDuration(0.05).sleep();
      }
      if (!target_pub_.getNumSubscribers()) throw std::runtime_error("Pick node did not subscribe to gated target");
      ros::WallDuration(0.15).sleep();
      transition(State::PLANNING_PICK, "Request lesson21 approach/descent/lift plan"); pickService(plan_client_);
      transition(State::EXECUTING_PICK, "Execute the cached plan once"); pickService(execute_client_);
      transition(State::DONE_COMMANDS, "Command sequence completed; base remains held. Verify object in gripper");
    } catch (const std::exception& error) {
      try { holdBase(true); } catch (const std::exception& hold_error) { ROS_ERROR("%s", hold_error.what()); }
      transition(State::FAILED, error.what());
    }
    { std::lock_guard<std::mutex> lock(data_mutex_); relay_enabled_ = false; }
    busy_ = false;
  }
  ros::NodeHandle nh_, pnh_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  NavClient nav_;
  ArmClient arm_execution_;
  std::unique_ptr<moveit::planning_interface::MoveGroupInterface> arm_;
  ros::Subscriber odom_sub_, joints_sub_, target_sub_;
  ros::Publisher status_pub_, target_pub_;
  ros::ServiceServer start_srv_, stop_srv_, station_srv_, transport_srv_, observe_srv_;
  ros::ServiceClient hold_client_, plan_client_, execute_client_;
  std::thread worker_;
  std::mutex data_mutex_;
  std::atomic<bool> busy_{false}, stop_requested_{false};
  bool allow_execution_, require_real_bridge_, stopped_ = false, relay_enabled_ = false;
  std::string source_topic_;
  ros::Time odom_stamp_, target_after_;
  sensor_msgs::JointState joints_;
  geometry_msgs::PointStamped target_;
  geometry_msgs::Point anchor_;
  double relay_radius_ = 0.01, relay_age_ = 0.7;
  const std::vector<std::string> joint_names_ = {"joint_base_second", "joint_second_third",
    "joint_third_fourth", "joint_fourth_fifth", "joint_fifth_sixth"};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "book_task");
  try {
    TaskCoordinator coordinator;
    ros::spin();
  } catch (const std::exception& error) { ROS_FATAL("%s", error.what()); return 1; }
  return 0;
}
