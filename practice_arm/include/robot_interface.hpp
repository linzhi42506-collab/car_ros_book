// robot_interface.hpp —— 执行层接口
// 现在只给一个"打印"的实现，方便在没有机器人的情况下把流程跑通。
// 以后接 ROS1 / ROS2 / 仿真，只要新写一个子类，别的代码一行都不用改。
#pragma once

#include "planner.hpp"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>

namespace arm {

class TrajectorySink
{
public:
  virtual ~TrajectorySink() = default;
  virtual bool send(const std::vector<Waypoint>& path, double seconds_per_step) = 0;
};

// 只打印，不动任何硬件
class ConsoleSink : public TrajectorySink
{
public:
  bool send(const std::vector<Waypoint>& path, double seconds_per_step) override
  {
    std::cout << "[ConsoleSink] 模拟下发 " << path.size() << " 个点，每点 "
              << seconds_per_step << " s\n";
    for (std::size_t i = 0; i < path.size(); ++i)
    {
      std::cout << "  #" << std::setw(3) << i << " " << std::setw(9) << path[i].stage << " q=[";
      for (std::size_t j = 0; j < path[i].q.size(); ++j)
        std::cout << (j ? ", " : "") << std::fixed << std::setprecision(3) << path[i].q[j];
      std::cout << "]  p=" << path[i].p.transpose() << "\n";
    }
    return true;
  }
};

// 以后接 ROS1 的写法（示意，不参与编译）：
//
// class Ros1Sink : public TrajectorySink {
// public:
//   explicit Ros1Sink(ros::NodeHandle& nh) : pub_(nh.advertise<trajectory_msgs::JointTrajectory>(
//       "/line_arm_controller/follow_joint_trajectory", 1)) {}
//   bool send(const std::vector<Waypoint>& path, double dt) override {
//     trajectory_msgs::JointTrajectory msg;
//     msg.joint_names = {"joint_base_second", ...};
//     for (auto& w : path) { trajectory_msgs::JointTrajectoryPoint p; p.positions = w.q; ... }
//     pub_.publish(msg);
//     return true;
//   }
// private:
//   ros::Publisher pub_;
// };

// 把轨迹写成 CSV，给 tools/view.py 做三维动画
inline bool writeCsv(const Model& m, const std::vector<Waypoint>& path,
                     const std::string& file, double seconds_per_step)
{
  std::ofstream f(file);
  if (!f) return false;
  f << "t,x,y,z";
  for (int j = 0; j < m.dof(); ++j) f << ",q" << j;
  for (std::size_t k = 0; k < m.chain.size(); ++k)
    f << ",p" << k << "x,p" << k << "y,p" << k << "z";
  f << "\n";
  f << std::fixed << std::setprecision(6);
  for (std::size_t i = 0; i < path.size(); ++i)
  {
    const auto frames = fkChain(m, path[i].q);
    f << i * seconds_per_step << "," << path[i].p.x() << "," << path[i].p.y() << "," << path[i].p.z();
    for (double v : path[i].q) f << "," << v;
    for (const auto& T : frames) f << "," << T.translation().x() << "," << T.translation().y()
                                   << "," << T.translation().z();
    f << "\n";
  }
  return true;
}

}  // namespace arm