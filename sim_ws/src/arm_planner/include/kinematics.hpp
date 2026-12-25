// kinematics.hpp —— 数值逆解（阻尼最小二乘）
// 只解位置（3 个约束、5 个自由度），姿态自由，和车上 positionIK 的思路一致。
#pragma once

#include "arm_model.hpp"

#include <Eigen/Cholesky>
#include <algorithm>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace arm {

struct IKOptions
{
  double tol = 0.001;                          // 位置容差 1 mm
  int max_iters = 200;
  int attempts = 24;                           // 随机重启次数
  double damping = 2.5e-5;                     // λ²，越大越稳、越慢
  double max_step = 0.15;                      // 单步关节上限（弧度）
  double joint_limit = 89.0 * std::acos(-1.0) / 180.0;
};

struct IKResult
{
  bool ok = false;
  std::vector<double> q;
  double error = std::numeric_limits<double>::infinity();
  Eigen::Vector3d nearest = Eigen::Vector3d::Zero();   // 迭代中离目标最近的点
  int iterations = 0;
  std::string reason;
};

// 数值雅可比：对每个关节做中心差分。
// 写起来简单、不容易错；代价是每次迭代要 2n 次正解。
// 学会了再换成解析雅可比会快很多。
inline Eigen::MatrixXd numericalJacobian(const Model& m, const std::vector<double>& q, double h = 1e-6)
{
  const int n = m.dof();
  Eigen::MatrixXd J(3, n);
  for (int j = 0; j < n; ++j)
  {
    std::vector<double> qp = q, qm = q;
    qp[j] += h;
    qm[j] -= h;
    J.col(j) = (tcp(m, qp) - tcp(m, qm)) / (2.0 * h);
  }
  return J;
}

inline void clampToLimits(std::vector<double>& q, double limit)
{
  for (auto& v : q) v = std::max(-limit, std::min(limit, v));
}

inline IKResult solvePosition(const Model& m, const Eigen::Vector3d& target,
                              const std::vector<double>& seed,
                              const IKOptions& opt = IKOptions())
{
  IKResult best;
  const int n = m.dof();
  std::mt19937 rng(20261110);
  std::uniform_real_distribution<double> uni(-opt.joint_limit, opt.joint_limit);

  for (int attempt = 0; attempt < opt.attempts; ++attempt)
  {
    std::vector<double> q = seed;
    q.resize(n, 0.0);
    if (attempt > 0)
      for (auto& v : q) v = uni(rng);
    clampToLimits(q, opt.joint_limit);

    for (int it = 0; it < opt.max_iters; ++it)
    {
      const Eigen::Vector3d p = tcp(m, q);
      const Eigen::Vector3d e = target - p;
      const double err = e.norm();
      if (err < best.error)
      {
        best.error = err;
        best.q = q;
        best.nearest = p;
      }
      if (err < opt.tol)
      {
        best.ok = true;
        best.q = q;
        best.nearest = p;
        best.iterations = it;
        return best;
      }

      const Eigen::MatrixXd J = numericalJacobian(m, q);
      const Eigen::Matrix3d JJt = J * J.transpose() + opt.damping * Eigen::Matrix3d::Identity();
      const Eigen::VectorXd dq = J.transpose() * JJt.ldlt().solve(e);
      if (!dq.allFinite()) break;

      const double mx = dq.cwiseAbs().maxCoeff();
      for (int j = 0; j < n; ++j)
        q[j] += (mx > opt.max_step ? dq[j] * (opt.max_step / mx) : dq[j]);
      clampToLimits(q, opt.joint_limit);
    }
  }
  best.ok = false;
  best.reason = "IK 未收敛";
  return best;
}

}  // namespace arm