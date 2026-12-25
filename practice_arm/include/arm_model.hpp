// arm_model.hpp —— 机械臂模型与正运动学
// 不依赖 ROS，编译只需要 Eigen。
#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <string>
#include <vector>

namespace arm {

// 一个关节（或一个固定连接）的 URDF 描述
struct Link
{
  std::string joint;        // 关节名
  Eigen::Vector3d xyz;      // origin 平移
  Eigen::Vector3d rpy;      // origin 姿态（固定轴 XYZ）
  Eigen::Vector3d axis;     // 关节转轴（关节坐标系下）
  bool fixed = false;       // 固定连接没有自由度
};

struct Model
{
  std::vector<Link> chain;  // 从基座到末端，顺序固定
  std::string base = "base_link";
  std::string tip  = "tool_tcp";

  // 这台车上的 5 轴臂；换臂只改这个函数
  static Model leArm5(double tcp_z = 0.115);

  int dof() const
  {
    int n = 0;
    for (const auto& l : chain) n += l.fixed ? 0 : 1;
    return n;
  }

  std::vector<std::string> jointNames() const
  {
    std::vector<std::string> names;
    for (const auto& l : chain) if (!l.fixed) names.push_back(l.joint);
    return names;
  }
};

inline Model Model::leArm5(double tcp_z)
{
  const double PI = std::acos(-1.0);
  Model m;
  m.chain = {
    {"joint_base_second",  { 0.125242473463226, -0.000193095267904064, 0.2035 },
                           { 0, 0, PI },     { 0, 0,  1 }, false},
    {"joint_second_third", {-0.00010051,         0.02754,              0.015  },
                           { PI / 2, 0, -PI }, { 0, 0, -1 }, false},
    {"joint_third_fourth", { 0,                  0.104,                0      },
                           { -PI, 0, -PI },  { 0, 0, -1 }, false},
    {"joint_fourth_fifth", { 0,                  0.08852,             -0.00096},
                           { 0, 0, 0 },      { 0, 0, -1 }, false},
    {"joint_fifth_sixth",  {-0.00074152,         0.059301,             0.025031},
                           { -PI / 2, 0, 0 },{ 0, 0,  1 }, false},
    {"sixth_to_tool_tcp",  { 0,                  0,                    tcp_z  },
                           { 0, 0, 0 },      { 0, 0,  1 }, true },
  };
  return m;
}

// URDF 的 rpy 是固定轴 XYZ：R = Rz(yaw) * Ry(pitch) * Rx(roll)
inline Eigen::Isometry3d originTransform(const Eigen::Vector3d& xyz, const Eigen::Vector3d& rpy)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
  T.translation() = xyz;
  return T;
}

// 返回每个连杆（按 chain 顺序）在基座系下的变换，最后一个就是 tip
inline std::vector<Eigen::Isometry3d> fkChain(const Model& m, const std::vector<double>& q)
{
  std::vector<Eigen::Isometry3d> out;
  out.reserve(m.chain.size());
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  std::size_t qi = 0;
  for (const auto& link : m.chain)
  {
    T = T * originTransform(link.xyz, link.rpy);
    if (!link.fixed)
    {
      Eigen::Isometry3d R = Eigen::Isometry3d::Identity();
      R.linear() = Eigen::AngleAxisd(q.at(qi++), link.axis).toRotationMatrix();
      T = T * R;
    }
    out.push_back(T);
  }
  return out;
}

inline Eigen::Isometry3d fk(const Model& m, const std::vector<double>& q)
{
  return fkChain(m, q).back();
}

inline Eigen::Vector3d tcp(const Model& m, const std::vector<double>& q)
{
  return fk(m, q).translation();
}

}  // namespace arm