#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <boost/bind/bind.hpp>
#include <ros/ros.h>
#include <actionlib/server/simple_action_server.h>
#include <control_msgs/FollowJointTrajectoryAction.h>
#include <sensor_msgs/JointState.h>
#include <serial/serial.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>

#include "arm_protocol.hpp"
#include "joint_config.hpp"

class ArmHardwareBridge
{
  using Angles = std::array<double,5>;
  using Clock = std::chrono::steady_clock;
  using Server = actionlib::SimpleActionServer<control_msgs::FollowJointTrajectoryAction>;
  
  struct Waypoint
  {
    double time;
    Angles position;
   };
   
 public:
   ArmHardwareBridge()
     : private_nh_("~"),
      server_(nh_, "/book_arm_controller/follow_joint_trajectory",
              boost::bind(&ArmHardwareBridge::execute, this,
                          boost::placeholders::_1), false)
  {
    private_nh_.param("dry_run", dry_run_, true);
    loadMappings();
    
    private_nh_.param("gripper_open_deg", gripper_open_deg_, -9.0);
    private_nh_.param("gripper_close_deg", gripper_close_deg_, 9.0);
    
    if (!std::isfinite(gripper_open_deg_) ||
    !std::isfinite(gripper_close_deg_) ||
    gripper_open_deg_ >= gripper_close_deg_ ||
    gripper_open_deg_ < mappings_[0].min_deg ||
    gripper_close_deg_ > mappings_[0].max_deg) {
  throw std::runtime_error("Invalid gripper open/close range");
}
    
    if (!dry_run_) {
      std::string port;
      private_nh_.param<std::string>("port", port, "/dev/learm");
      serial_.setPort(port);
      serial_.setBaudrate(9600);
      serial_.setBytesize(serial::eightbits);
      serial_.setParity(serial::parity_none);
      serial_.setStopbits(serial::stopbits_one);
      serial_.setFlowcontrol(serial::flowcontrol_none);
      serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
      serial_.setTimeout(timeout);
      serial_.open();
      if (!serial_.isOpen()) {
        throw std::runtime_error("Cannot open arm port");
      }
    }
    state_pub_ = nh_.advertise<sensor_msgs::JointState>(
      "/book_arm/estimated_joint_states", 1);
    init_service_ = nh_.advertiseService(
      "/book_arm/initialize", &ArmHardwareBridge::initialize, this);
    grip_service_ = nh_.advertiseService(
      "/book_arm/gripper", &ArmHardwareBridge::gripper, this);
    timer_ = nh_.createTimer(ros::Duration(0.05),
                            &ArmHardwareBridge::timerCallback, this);
    server_.start();
    ROS_WARN("Bridge ready; dry_run=%s. State is OPEN-LOOP ESTIMATE. Call initialize first.",
             dry_run_ ? "true" : "false");
  }

  ~ArmHardwareBridge() { server_.shutdown(); }

private:
  void loadMappings()
  {
    const std::array<std::string, 6> names = {{
      "gripper", "wrist_roll", "wrist_pitch", "elbow", "shoulder", "base"
    }};
    for (std::size_t i = 0; i < names.size(); ++i) {
      JointConfig &config = mappings_[i];
      config.name = names[i];
      const std::string prefix = "joints/" + names[i];
      if (!private_nh_.getParam(prefix + "/id", config.id) ||
          !private_nh_.getParam(prefix + "/reference_position", config.reference_position) ||
          !private_nh_.getParam(prefix + "/direction", config.direction) ||
          !private_nh_.getParam(prefix + "/units_per_degree", config.units_per_degree) ||
          !private_nh_.getParam(prefix + "/min_deg", config.min_deg) ||
          !private_nh_.getParam(prefix + "/max_deg", config.max_deg)) {
        throw std::runtime_error("Missing mapping: " + names[i]);
      }
      validateJointConfig(config);
      if (config.id != static_cast<int>(i + 1)) {
        throw std::runtime_error("Unexpected servo ID: " + names[i]);
      }
    }
    if (mappings_[0].min_deg > -9.0 || mappings_[0].max_deg < 9.0) {
      throw std::runtime_error("Gripper mapping must include -9 and +9 degrees");
    }
  }

  std::array<int, 6> positions(const Angles &q, double grip_deg) const
  {
    std::array<int, 6> output;
    output[0] = angleToPosition(mappings_[0], grip_deg);
    for (std::size_t i = 0; i < q.size(); ++i) {
      const std::size_t servo_index = 5 - i;
      output[servo_index] = angleToPosition(
        mappings_[servo_index], q[i] * 180.0 / 3.141592653589793);
    }
    return output;
  }

  void send(const Angles &q, double grip_deg, int duration_ms)
  {
    const std::vector<std::uint8_t> packet =
      buildSixServoPacket(positions(q, grip_deg), duration_ms);
    if (!dry_run_ && serial_.write(packet) != packet.size()) {
      throw std::runtime_error("Incomplete serial write");
    }
  }

  bool getState(Angles &q, double &grip_deg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    q = estimated_;
    grip_deg = grip_deg_;
    return initialized_;
  }

  void setEstimate(const Angles &q)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    estimated_ = q;
  }

  void publishState()
  {
    Angles q;
    double grip_deg;
    if (!getState(q, grip_deg)) {
      return;
    }
    sensor_msgs::JointState message;
    message.header.stamp = ros::Time::now();
    message.name.assign(joint_names_.begin(), joint_names_.end());
    message.position.assign(q.begin(), q.end());
    state_pub_.publish(message);
  }

  void timerCallback(const ros::TimerEvent &) { publishState(); }

  bool initialize(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response)
  {
    std::unique_lock<std::mutex> operation(operation_mutex_, std::try_to_lock);
    if (!operation.owns_lock()) {
      response.message = "Arm busy";
      return true;
    }
    Angles q;
    double grip;
    if (getState(q, grip)) {
      response.success = true;
      response.message = "Already initialized; no command sent";
      return true;
    }
    try {
      const Angles zero = {{0, 0, 0, 0, 0}};
      send(zero, 0.0, 2000);
      ros::WallDuration(2.05).sleep();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        estimated_ = zero;
        grip_deg_ = 0.0;
        initialized_ = true;
      }
      publishState();
      response.success = true;
      response.message = "Home command completed by time; position is estimated, not measured";
    } catch (const std::exception &error) {
      response.message = error.what();
    }
    return true;
  }

  bool gripper(std_srvs::SetBool::Request &request, std_srvs::SetBool::Response &response)
  {
    std::unique_lock<std::mutex> operation(operation_mutex_, std::try_to_lock);
    Angles q;
    double grip;
    if (!operation.owns_lock() || !getState(q, grip)) {
      response.message = "Arm busy or not initialized";
      return true;
    }
    try {  
      const double target = request.data ? gripper_close_deg_ : gripper_open_deg_;
      send(q, target, 500);
      ros::WallDuration(0.55).sleep();
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        grip_deg_ = target;
      }
      response.success = true;
      response.message = "Gripper command completed by time; no measured feedback";
    } catch (const std::exception &error) {
      markFault();
      response.message = error.what();
    }
    return true;
  }

  std::vector<Waypoint> readTrajectory(
    const trajectory_msgs::JointTrajectory &trajectory, const Angles &start)
  {
    if (trajectory.joint_names.size() != 5 || trajectory.points.empty()) {
      throw std::invalid_argument("Expected five joints and at least one point");
    }
    std::array<std::size_t, 5> indices;
    for (std::size_t j = 0; j < joint_names_.size(); ++j) {
      if (std::count(trajectory.joint_names.begin(), trajectory.joint_names.end(),
                     joint_names_[j]) != 1) {
        throw std::invalid_argument("Missing or duplicate joint: " + joint_names_[j]);
      }
      indices[j] = std::distance(trajectory.joint_names.begin(),
        std::find(trajectory.joint_names.begin(), trajectory.joint_names.end(), joint_names_[j]));
    }
    std::vector<Waypoint> path;
    double previous = -1.0;
    for (const trajectory_msgs::JointTrajectoryPoint &point : trajectory.points) {
      Waypoint next;
      next.time = point.time_from_start.toSec();
      if (point.positions.size() != 5 || next.time < 0.0 ||
          next.time <= previous || !std::isfinite(next.time)) {
        throw std::invalid_argument("Invalid positions or non-increasing trajectory times");
      }
      for (std::size_t j = 0; j < indices.size(); ++j) {
        next.position[j] = point.positions[indices[j]];
      }
      positions(next.position, 0.0);  // Validate all angles before any packet is sent.
      path.push_back(next);
      previous = next.time;
    }
    if (path.front().time == 0.0) {
      for (std::size_t j = 0; j < start.size(); ++j) {
        if (std::abs(start[j] - path.front().position[j]) > 0.02) {
          throw std::invalid_argument("Trajectory start differs from estimated state");
        }
      }
    } else {
      path.insert(path.begin(), Waypoint{0.0, start});
    }
    if (path.back().time < 0.1 || path.back().time > 120.0) {
      throw std::invalid_argument("Trajectory duration must be 0.1..120 seconds");
    }
    return path;
  }

  Angles sample(const std::vector<Waypoint> &path, double time) const
  {
    for (std::size_t i = 1; i < path.size(); ++i) {
      if (time <= path[i].time) {
        const double ratio = std::max(0.0, std::min(1.0,
          (time - path[i - 1].time) / (path[i].time - path[i - 1].time)));
        Angles q;
        for (std::size_t j = 0; j < q.size(); ++j) {
          q[j] = path[i - 1].position[j] + ratio *
            (path[i].position[j] - path[i - 1].position[j]);
        }
        return q;
      }
    }
    return path.back().position;
  }

  void markFault()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    initialized_ = false;
  }

  void execute(const control_msgs::FollowJointTrajectoryGoalConstPtr &goal)
  {
    control_msgs::FollowJointTrajectoryResult result;
    std::unique_lock<std::mutex> operation(operation_mutex_, std::try_to_lock);
    Angles start;
    double grip;
    if (!operation.owns_lock() || !getState(start, grip)) {
      result.error_code = result.INVALID_GOAL;
      result.error_string = "Arm busy or not initialized";
      server_.setAborted(result);
      return;
    }
    std::vector<Waypoint> path;
    try {
      if (!goal->path_tolerance.empty() || !goal->goal_tolerance.empty()) {
        throw std::invalid_argument("Measured tracking tolerances are unsupported in open-loop mode");
      }
      path = readTrajectory(goal->trajectory, start);
      double min_interval = 120.0;
      for (std::size_t i = 1; i < path.size(); ++i) {
        min_interval = std::min(min_interval, path[i].time - path[i - 1].time);
      }
      const double scale = std::max(1.0, 0.08 / min_interval);
      if (scale > 4.0) {
        throw std::invalid_argument("Trajectory too dense for UART: an interval is below 20 ms");
      }
      for (Waypoint &point : path) {
        point.time *= scale;
      }
      // Split only within each original segment: retain every original corner.
      std::vector<Waypoint> scheduled;
      scheduled.push_back(path.front());
      for (std::size_t i = 1; i < path.size(); ++i) {
        const double interval = path[i].time - path[i - 1].time;
        const int count = std::max(1, static_cast<int>(std::floor(interval / 0.08)));
        for (int part = 1; part <= count; ++part) {
          const double ratio = static_cast<double>(part) / count;
          Waypoint point;
          point.time = path[i - 1].time + interval * ratio;
          for (std::size_t j = 0; j < start.size(); ++j) {
            point.position[j] = path[i - 1].position[j] + ratio *
              (path[i].position[j] - path[i - 1].position[j]);
          }
          if (part == count) {
            point = path[i];
          }
          scheduled.push_back(point);
        }
      }
      path.swap(scheduled);
      ROS_INFO("All original corners retained; %zu commands, time scale %.3f, duration %.3f s",
               path.size() - 1, scale, path.back().time);
    } catch (const std::exception &error) {
      result.error_code = result.INVALID_GOAL;
      result.error_string = error.what();
      server_.setAborted(result);
      return;
    }
    if (!goal->trajectory.header.stamp.isZero()) {
      const double delay = (goal->trajectory.header.stamp - ros::Time::now()).toSec();
      if (delay < -0.5) {
        result.error_code = result.OLD_HEADER_TIMESTAMP;
        result.error_string = "Trajectory start stamp is too old";
        server_.setAborted(result);
        return;
      }
      const Clock::time_point wait_start = Clock::now();
      while (ros::ok() && !server_.isPreemptRequested() &&
             std::chrono::duration<double>(Clock::now() - wait_start).count() < delay) {
        ros::WallDuration(0.01).sleep();
      }
    }
    try {
      const Clock::time_point begin = Clock::now();
      for (std::size_t step = 1; step < path.size(); ++step) {
        if (!ros::ok() || server_.isPreemptRequested()) {
          ros::WallDuration(0.04).sleep();
          result.error_string = "Cancelled after last bounded command; physical stop is not measured";
          server_.setPreempted(result);
          return;
        }
        const double target_time = path[step].time;
        const double elapsed = std::chrono::duration<double>(Clock::now() - begin).count();
        const double remaining = target_time - elapsed;
        if (remaining < 0.03) {
          throw std::runtime_error("Execution deadline missed; no remaining trajectory was queued");
        }
        send(path[step].position, grip,
             static_cast<int>(std::ceil(remaining * 1000.0)));
        double now;
        do {
          now = std::chrono::duration<double>(Clock::now() - begin).count();
          setEstimate(sample(path, std::min(now, target_time)));
          if (!ros::ok()) {
            break;
          }
          ros::WallDuration(0.01).sleep();
        } while (now < target_time);
      }
      // Allow one short serial frame to leave the UART before accepting another command.
      ros::WallDuration(0.04).sleep();
      setEstimate(path.back().position);
      if (!ros::ok() || server_.isPreemptRequested()) {
        result.error_string = "Cancelled; no further trajectory commands sent";
        server_.setPreempted(result);
        return;
      }
      result.error_code = result.SUCCESSFUL;
      result.error_string = "OPEN_LOOP: packets sent and planned time elapsed; position not measured";
      server_.setSucceeded(result);
      ROS_WARN("%s", result.error_string.c_str());
    } catch (const std::exception &error) {
      markFault();
      result.error_code = result.PATH_TOLERANCE_VIOLATED;
      result.error_string = error.what();
      server_.setAborted(result);
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle private_nh_;
  Server server_;
  serial::Serial serial_;
  std::array<JointConfig, 6> mappings_;
  const std::array<std::string, 5> joint_names_ = {{
    "joint_base_second", "joint_second_third", "joint_third_fourth",
    "joint_fourth_fifth", "joint_fifth_sixth"
  }};
  Angles estimated_ = {{0, 0, 0, 0, 0}};
  double grip_deg_ = 0.0;
  double gripper_open_deg_ = -9.0;
  double gripper_close_deg_ = 9.0;
  bool initialized_ = false;
  bool dry_run_ = true;
  std::mutex state_mutex_;
  std::mutex operation_mutex_;
  ros::Publisher state_pub_;
  ros::ServiceServer init_service_;
  ros::ServiceServer grip_service_;
  ros::Timer timer_;
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "arm_hardware_bridge");
  try {
    ArmHardwareBridge node;
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL("Arm bridge failed: %s", error.what());
    return 1;
  }
  return 0;
}
