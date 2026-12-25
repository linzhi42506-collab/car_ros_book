// main.cpp —— 命令行入口
// 用法：
//   ./arm_plan --target 0.40 0.00 0.05
//   ./arm_plan --target 0.40 0.00 0.05 --start 0 0 0 0 0 --approach 0.06
//   ./arm_plan --demo 300               # 随机目标，统计成功率
#include "planner.hpp"
#include "robot_interface.hpp"

#include <cstdlib>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {

void usage()
{
  std::cout <<
    "用法:\n"
    "  ./arm_plan --target X Y Z [--start q1 q2 q3 q4 q5] [--approach m] [--step m]\n"
    "              [--tcp m] [--csv out/trajectory.csv] [--sink console]\n"
    "  ./arm_plan --demo N\n"
    "\n"
    "示例:\n"
    "  ./arm_plan --target 0.40 0.00 0.05\n"
    "  ./arm_plan --target 0.42 0.00 0.02 --approach 0.08\n";
}

std::vector<double> parseDoubles(int argc, char** argv, int from, int count)
{
  std::vector<double> out;
  for (int i = 0; i < count && from + i < argc; ++i) out.push_back(std::atof(argv[from + i]));
  return out;
}

void printModelSummary(const arm::Model& m)
{
  std::cout << "模型: " << m.base << " -> " << m.tip << "，自由度 " << m.dof() << "\n";
  const auto names = m.jointNames();
  std::cout << "关节: ";
  for (std::size_t i = 0; i < names.size(); ++i) std::cout << (i ? ", " : "") << names[i];
  std::cout << "\n";
}

// 零点正解，用来确认模型没抄错（应等于 0.1261 -0.0037 0.5853）
void printZeroPose(const arm::Model& m)
{
  std::vector<double> zero(m.dof(), 0.0);
  std::cout << "零点 tool_tcp = " << arm::tcp(m, zero).transpose() << "\n";
}

}  // namespace

int main(int argc, char** argv)
{
  double tcp_z = 0.115;
  double approach = 0.06;
  double step = 0.003;
  std::string csv = "out/trajectory.csv";
  std::vector<double> target, start;
  int demo = 0;

  for (int i = 1; i < argc; ++i)
  {
    const std::string a = argv[i];
    if (a == "--target" && i + 3 < argc)       { target = parseDoubles(argc, argv, i + 1, 3); i += 3; }
    else if (a == "--start" && i + 5 < argc)   { start = parseDoubles(argc, argv, i + 1, 5); i += 5; }
    else if (a == "--approach" && i + 1 < argc){ approach = std::atof(argv[++i]); }
    else if (a == "--step" && i + 1 < argc)    { step = std::atof(argv[++i]); }
    else if (a == "--tcp" && i + 1 < argc)     { tcp_z = std::atof(argv[++i]); }
    else if (a == "--csv" && i + 1 < argc)     { csv = argv[++i]; }
    else if (a == "--demo" && i + 1 < argc)    { demo = std::atoi(argv[++i]); }
    else if (a == "-h" || a == "--help")       { usage(); return 0; }
  }

  const arm::Model model = arm::Model::leArm5(tcp_z);
  printModelSummary(model);
  printZeroPose(model);

  arm::ConsoleSink sink;

  // ---------- 模式一：随机目标统计成功率 ----------
  if (demo > 0)
  {
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> ux(0.25, 0.50), uy(-0.15, 0.15), uz(0.00, 0.10);
    int ok = 0;
    double short_sum = 0.0;
    int short_n = 0;
    for (int i = 0; i < demo; ++i)
    {
      const Eigen::Vector3d t(ux(rng), uy(rng), uz(rng));
      const std::vector<double> seed(model.dof(), 0.0);
      const auto r = arm::planGrasp(model, t, seed);
      if (r.ok) ++ok;
      else if (r.shortfall_mm > 0) { short_sum += r.shortfall_mm; ++short_n; }
    }
    std::cout << "\n随机目标 " << demo << " 个，规划成功 " << ok << " 个（"
              << (100.0 * ok / demo) << "%）\n";
    if (short_n) std::cout << "失败中可量化的平均差距 " << (short_sum / short_n) << " mm\n";
    return 0;
  }

  // ---------- 模式二：指定目标点 ----------
  if (target.size() != 3)
  {
    usage();
    return 1;
  }
  if (start.empty()) start.assign(model.dof(), 0.0);

  const Eigen::Vector3d t(target[0], target[1], target[2]);
  std::cout << "\n目标点 = " << t.transpose() << "\n";

  arm::PlanOptions opt;
  opt.approach = approach;
  opt.step = step;
  const auto result = arm::planGrasp(model, t, start, opt);

  if (!result.ok)
  {
    std::cout << "规划失败: " << result.reason << "\n";
    if (result.shortfall_mm > 0)
      std::cout << "最近可达点 = " << result.nearest.transpose() << "，还差 "
                << result.shortfall_mm << " mm\n";
    return 2;
  }

  std::cout << "规划成功: " << result.path.size() << " 个点，最大相邻关节变化 "
            << result.max_jump << " rad\n";
  std::cout << "终点正解位置 = " << arm::tcp(model, result.path.back().q).transpose() << "\n\n";

  sink.send(result.path, 0.02);
  if (arm::writeCsv(model, result.path, csv, 0.02))
    std::cout << "\n轨迹已写入 " << csv << "（可用 tools/view.py 播放）\n";
  return 0;
}
