// test_failure.cpp —— 验收"失败可见 + 多起点"这两项改动
//
// 你要先实现 core_skeleton.hpp 里的：
//   struct IKResult
//   solveIKEx(...)
//   struct PlanResult
//   planDescentEx(...)
//
// 然后把 solveIK / planDescent 改成薄包装（调用上面两个），这样原来的 test_core 还能过。
//
// 跑法：
//   make test_failure && ./test_failure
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

std::string mm(double v)
{
  std::ostringstream s;
  s << std::fixed << std::setprecision(2) << v * 1000.0 << " mm";
  return s.str();
}

}  // namespace

int main()
{
  const auto c = learn::chain();
  const std::vector<double> q0(5, 0.0);

  // ---------------- 1. 可达点：必须 ok ----------------
  {
    const Eigen::Vector3d target(0.40, 0.0, 0.05);
    const auto r = learn::solveIKEx(c, target, q0);
    check(r.ok, "1. 可达点 solveIKEx 返回 ok == true");
    check(r.error < 1e-3, "1b. 可达点误差 < 1 mm", "实际 " + mm(r.error));
  }

  // ---------------- 2. 不可达点：必须 ok == false ----------------
  {
    const Eigen::Vector3d target(0.46, 0.0, 0.058);
    const auto r = learn::solveIKEx(c, target, q0);
    check(!r.ok, "2. 不可达点 solveIKEx 返回 ok == false");
    check(r.error > 0.020, "2b. 不可达点误差 > 20 mm（记录下来了）", "实际 " + mm(r.error));
  }

  // ---------------- 3. 规划成功时 ----------------
  {
    const Eigen::Vector3d target(0.40, 0.0, 0.05);
    const auto p = learn::planDescentEx(c, target, q0);
    check(p.ok, "3. 可达点 planDescentEx 返回 ok == true");
    check(p.path.size() >= 20, "3b. 路径点数 >= 20", "实际 " + std::to_string(p.path.size()) + " 个");
    check(p.failed_step < 0, "3c. 成功时 failed_step == -1");
  }

  // ---------------- 4. 规划失败时：要说清楚死在第几步 ----------------
  {
    const Eigen::Vector3d target(0.46, 0.0, 0.058);
    const auto p = learn::planDescentEx(c, target, q0);
    check(!p.ok, "4. 不可达点 planDescentEx 返回 ok == false");
    check(p.failed_step >= 0, "4b. 记录了失败步数", "failed_step=" + std::to_string(p.failed_step));
    check(p.error > 0.001, "4c. 记录了失败误差（>1 mm，不为零）", "实际 " + mm(p.error));
    std::cout << "      失败点 = (" << p.failed_point.x() << ", " << p.failed_point.y() << ", "
              << p.failed_point.z() << ")\n";
  }

  std::cout << "================================\n";
  if (g_fail == 0)
    std::cout << "\033[32m失败可见性验收通过\033[0m\n";
  else
    std::cout << "\033[31m还有 " << g_fail << " 项没通过\033[0m\n";
  return g_fail == 0 ? 0 : 1;
}