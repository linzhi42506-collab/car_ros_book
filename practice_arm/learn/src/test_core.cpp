// test_core.cpp —— 测试已经写好了，你只负责让它们变绿。
//
//   make && ./test_core
//
// 5 个测试对应 5 个 TODO。红一个就补一个，不用一次全写完。
#include <cmath>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "core_skeleton.hpp"

namespace {

int g_fail = 0;

void check(bool ok, const std::string& name, const std::string& detail = "")
{
  if (ok)
  {
    std::cout << "\033[32m[PASS]\033[0m " << name << "\n";
  }
  else
  {
    std::cout << "\033[31m[FAIL]\033[0m " << name;
    if (!detail.empty()) std::cout << "   → " << detail;
    std::cout << "\n";
    ++g_fail;
  }
}

double norm3(const Eigen::Vector3d& a, const Eigen::Vector3d& b) { return (a - b).norm(); }

std::string mm(double v)
{
  std::ostringstream s;
  s << std::fixed << std::setprecision(4) << v * 1000.0 << " mm";
  return s.str();
}

// ---------------------------------------------------------------------------
void test1_origin()
{
  // rpy = (0,0,pi/2) 表示绕 z 转 90°，x 轴应该转到 y 轴
  const auto T = learn::originTransform({0.1, 0.2, 0.3}, {0.0, 0.0, std::acos(-1.0) / 2});
  const Eigen::Vector3d p = T * Eigen::Vector3d(0, 0, 0);
  const Eigen::Vector3d x = T.linear() * Eigen::Vector3d::UnitX();

  check(norm3(p, Eigen::Vector3d(0.1, 0.2, 0.3)) < 1e-9, "1. originTransform 平移正确",
        "得到 " + std::to_string(p.x()) + "," + std::to_string(p.y()) + "," + std::to_string(p.z()));

  check((x - Eigen::Vector3d(0, 1, 0)).norm() < 1e-6, "1b. originTransform 旋转正确",
        "x 轴转到了 (" + std::to_string(x.x()) + "," + std::to_string(x.y()) + ")");
}

// ---------------------------------------------------------------------------
void test2_fk()
{
  const auto c = learn::chain();
  const std::vector<double> zero(5, 0.0);
  const Eigen::Vector3d p0 = learn::tcp(c, zero);
  const Eigen::Vector3d expect0(0.126085, -0.0036621, 0.585321);
  check(norm3(p0, expect0) < 1e-4, "2. 零点 FK = (0.1261, -0.0037, 0.5853)",
        "得到 " + std::to_string(p0.x()) + ", " + std::to_string(p0.y()) + ", " + std::to_string(p0.z()));

  const std::vector<double> q{0.3, -0.4, 0.5, 0.2, 0.1};
  const Eigen::Vector3d p1 = learn::tcp(c, q);
  const Eigen::Vector3d expect1(-0.12664918, -0.081743496, 0.449038363);
  check(norm3(p1, expect1) < 1e-4, "2b. 任意姿态 FK 正确", "得到 " + std::to_string(p1.x()) + ", " +
                                                                  std::to_string(p1.y()) + ", " + std::to_string(p1.z()));
}

// ---------------------------------------------------------------------------
void test3_jacobian()
{
  const auto c = learn::chain();
  const std::vector<double> q{0.2, 0.3, -0.4, 0.1, 0.0};
  const Eigen::MatrixXd J = learn::jacobian(c, q);

  bool shape = (J.rows() == 3 && J.cols() == 5);
  check(shape, "3. 雅可比形状是 3x5", "得到 " + std::to_string(J.rows()) + "x" + std::to_string(J.cols()));
  check(J.cwiseAbs().maxCoeff() > 1e-6, "3a. 雅可比不是全零", "全是 0，说明还没算");

  // 性质：J * dq 应该约等于 位置的变化量
  Eigen::VectorXd dq(5);
  dq << 1e-4, -2e-4, 3e-4, -1e-4, 2e-4;
  const Eigen::Vector3d p0 = learn::tcp(c, q);
  std::vector<double> q2 = q;
  for (int i = 0; i < 5; ++i) q2[i] += dq[i];
  const Eigen::Vector3d p1 = learn::tcp(c, q2);
  const Eigen::Vector3d predicted = J * dq;
  const double err = (predicted - (p1 - p0)).norm();
  check(err < 1e-6, "3b. J*dq ≈ 实际位移", "偏差 " + mm(err));
}

// ---------------------------------------------------------------------------
void test4_ik()
{
  const auto c = learn::chain();
  const Eigen::Vector3d target(0.40, 0.0, 0.05);
  const std::vector<double> seed(5, 0.0);
  const auto q = learn::solveIK(c, target, seed);
  const double err = norm3(learn::tcp(c, q), target);
  check(err < 1e-3, "4. 逆解到 (0.40, 0, 0.05)，误差 < 1 mm", "实际 " + mm(err));
}

// ---------------------------------------------------------------------------
void test5_plan()
{
  const auto c = learn::chain();
  const std::vector<double> start(5, 0.0);
  const Eigen::Vector3d target(0.40, 0.0, 0.05);
  const auto path = learn::planDescent(c, target, start);

  check(path.size() >= 20, "5. 下降路径点数 ≥ 20", "得到 " + std::to_string(path.size()) + " 个");

  if (path.empty()) return;

  const double err = norm3(learn::tcp(c, path.back()), target);
  check(err < 1e-3, "5b. 最后一点落在目标上", "实际 " + mm(err));

  double max_jump = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i)
    for (std::size_t j = 0; j < path[i].size(); ++j)
      max_jump = std::max(max_jump, std::abs(path[i][j] - path[i - 1][j]));
  check(max_jump < 0.15, "5c. 相邻两点关节不跳变", "最大 " + std::to_string(max_jump) + " rad");
}

}  // namespace

int main()
{
  std::cout << "=========== 开始测试 ===========\n";
  test1_origin();
  test2_fk();
  test3_jacobian();
  test4_ik();
  test5_plan();
  std::cout << "================================\n";
  if (g_fail == 0)
    std::cout << "\033[32m全部通过（" << "9/9）\033[0m\n";
  else
    std::cout << "\033[31m还有 " << g_fail << " 项没通过\033[0m\n";
  return g_fail == 0 ? 0 : 1;
}