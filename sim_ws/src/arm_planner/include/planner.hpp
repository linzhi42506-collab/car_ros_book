// planner.hpp —— 从抓取点生成关节轨迹（先到上方点，再沿直线下降）
#pragma once

#include "kinematics.hpp"

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

namespace arm {

struct Waypoint
{
  std::vector<double> q;
  Eigen::Vector3d p;
  std::string stage;   // "approach" / "descent"
};

struct PlanOptions
{
  double approach = 0.06;         // 抓取点上方多高开始下降
  double step = 0.003;            // 下降步长
  double max_joint_jump = 0.15;   // 相邻两点允许的最大关节变化（弧度）
};

struct PlanResult
{
  bool ok = false;
  std::string reason;
  std::vector<Waypoint> path;     // 含上方点和完整下降过程
  double max_jump = 0.0;
  double shortfall_mm = 0.0;      // 不可达时，最近可达点还差多少
  Eigen::Vector3d nearest = Eigen::Vector3d::Zero();
};

inline PlanResult planGrasp(const Model& m, const Eigen::Vector3d& target,
                            const std::vector<double>& start_q,
                            const PlanOptions& opt = PlanOptions())
{
  PlanResult r;
  const Eigen::Vector3d above = target + Eigen::Vector3d(0, 0, opt.approach);

  // 1) 先解上方点
  const IKResult ra = solvePosition(m, above, start_q);
  if (!ra.ok)
  {
    r.shortfall_mm = ra.error * 1000.0;
    r.nearest = ra.nearest;
    std::ostringstream s;
    s << "上方点不可达：最近可达点还差 " << r.shortfall_mm << " mm";
    r.reason = s.str();
    return r;
  }
  r.path.push_back({ra.q, above, "approach"});

  // 2) 解抓取点（用上方点的关节角当种子，保证姿态连续）
  const IKResult rg = solvePosition(m, target, ra.q);
  if (!rg.ok)
  {
    r.shortfall_mm = rg.error * 1000.0;
    r.nearest = rg.nearest;
    std::ostringstream s;
    s << "抓取点不可达：最近可达点还差 " << r.shortfall_mm << " mm";
    r.reason = s.str();
    return r;
  }

  // 3) 沿直线逐点下降，每一步都从上一状态续解
  IKOptions once;
  once.attempts = 1;              // 不随机重启，只从上一状态往下走
  const int count = std::max(2, static_cast<int>(std::ceil(opt.approach / opt.step)));
  std::vector<double> prev = ra.q;
  for (int i = 1; i <= count; ++i)
  {
    const double s = static_cast<double>(i) / count;
    const Eigen::Vector3d p = above + (target - above) * s;
    const IKResult ri = solvePosition(m, p, prev, once);
    if (!ri.ok)
    {
      std::ostringstream mes;
      mes << "第 " << i << '/' << count << " 步（z=" << static_cast<int>(std::lround(p.z() * 1000))
          << " mm）解不出来，差 " << static_cast<int>(std::lround(ri.error * 1000)) << " mm";
      r.reason = mes.str();
      r.shortfall_mm = ri.error * 1000.0;
      return r;
    }
    double jump = 0.0;
    for (std::size_t j = 0; j < ri.q.size(); ++j)
      jump = std::max(jump, std::abs(ri.q[j] - prev[j]));
    r.max_jump = std::max(r.max_jump, jump);
    if (jump > opt.max_joint_jump)
    {
      std::ostringstream mes;
      mes << "第 " << i << '/' << count << " 步关节跳变过大（" << jump << " rad），可能是奇异点";
      r.reason = mes.str();
      return r;
    }
    prev = ri.q;
    r.path.push_back({ri.q, p, "descent"});
  }

  r.ok = true;
  r.reason = "规划成功";
  return r;
}

}  // namespace arm