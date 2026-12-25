// core_skeleton.hpp —— 你要填的骨架
//
// 规则：只填标了 TODO 的函数体，别的都不要改。
// 每个函数上面都写了"这一步干什么"，照着写就行。
// 写完编译：make && ./test_core
#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <limits>
#include <random>
#include <cmath>
#include <string>
#include <vector>

namespace learn {

// ---------------------------------------------------------------------------
// 数据结构：一个关节
// 已经写好，不用改。
// ---------------------------------------------------------------------------
struct Link
{
  std::string joint;       // 名字
  Eigen::Vector3d xyz;     // origin 平移，装在那里
  Eigen::Vector3d rpy;     // origin 转角，装的时候旋转多少度
  Eigen::Vector3d axis;    // 转轴，绕哪个轴转
  bool fixed = false;      // 固定连接没有自由度
};

// 关节表：从 URDF 抄的，已经写好，不用改。
inline std::vector<Link> chain()
{
  const double PI = std::acos(-1.0);
  return {
    {"joint_base_second",  {0.125242473463226, -0.000193095267904064, 0.2035}, {0, 0, PI}, {0, 0, 1}, false},
    {"joint_second_third", {-0.00010051, 0.02754, 0.015}, {1.5708, 0, -3.1416}, {0, 0, -1}, false},
    {"joint_third_fourth", {0, 0.104, 0}, {-PI, 0, -PI}, {0, 0, -1}, false},
    {"joint_fourth_fifth", {0, 0.08852, -0.00096}, {0, 0, 0}, {0, 0, -1}, false},
    {"joint_fifth_sixth",  {-0.00074152, 0.059301, 0.025031}, {-1.5708, 0, 0}, {0, 0, 1}, false},
    {"sixth_to_tool_tcp",  {0, 0, 0.115}, {0, 0, 0}, {0, 0, 1}, true},
  };
}

// ---------------------------------------------------------------------------
// 函数 1：把 URDF 的 xyz + rpy 变成一个 4x4 变换
//
// 这一步干什么：
//   1) 先用 rpy 算出一个 3x3 旋转矩阵 R
//   2) 把 R 放到 4x4 的左上角 3x3
//   3) 把 xyz 放到 4x4 的最后一列（前三行）
//
// 提示：
//   - 三个基本旋转：绕 x 转 roll、绕 y 转 pitch、绕 z 转 yaw
//   - URDF 的约定是 R = Rz(yaw) * Ry(pitch) * Rx(roll)
//   - Eigen 里可以直接用 Eigen::AngleAxisd(角度, 轴).toRotationMatrix()
// ---------------------------------------------------------------------------
Eigen::Isometry3d originTransform(const Eigen::Vector3d& xyz, const Eigen::Vector3d& rpy)
{
  double roll = rpy(0);
  double pitch = rpy(1);
  double yaw = rpy(2);
  //欧辣椒转换成3x3旋转矩阵
  Eigen::Matrix3d Rx = Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()).toRotationMatrix();
  Eigen::Matrix3d Ry = Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Matrix3d Rz = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  
  //3个旋转矩阵相乘得到最终的旋转矩阵
  Eigen::Matrix3d R = Rz * Ry * Rx;

  //xyz放在4x4齐次矩阵
  Eigen::Matrix4d T = Eigen::Matrix4d::Identity();//构造齐次单位矩阵，创建T的Matrix4d对象，Identity函数
                                                  //将其初始化为单位矩阵
  /*
  block<行数，列数>（起始行号，起始列号），选中其中一块区域
  Eigen的矩阵分块截取/赋值语法
  T=『R  t}    
    『0t 1}
  */
  T.block<3,3>(0,0) = R; //左上旋转
  T.block<3,1>(0,3) = xyz;//第四列前三行填入平移

   return Eigen::Isometry3d(T);}

// ---------------------------------------------------------------------------
// 函数 2：正运动学，返回每个连杆的变换
//
// 这一步干什么：
//   T = 单位矩阵
//   第几个关节 qi = 0
//   对 chain 里的每个 link：
//       T = T * originTransform(link.xyz, link.rpy)     ← 先"装到位置上"
//       如果 link 不是固定的：
//           T = T * 绕 link.axis 转 q[qi]              ← 再"转它自己"
//           qi = qi + 1                                ← 用完了才 +1
//       把当前的 T 存进结果列表
//   返回结果列表
//
// 提示：
//   - 存结果的写法：std::vector<Eigen::Isometry3d> out; out.push_back(T);
//   - 绕轴转的写法同函数 1：Eigen::AngleAxisd(q[qi], link.axis)
//   - 注意：固定关节没有角度，不能让它消耗 qi
// ---------------------------------------------------------------------------
inline std::vector<Eigen::Isometry3d> fkChain(const std::vector<Link>& c, const std::vector<double>& q)
{
  std::vector<Eigen::Isometry3d> out;
  //初始累积变换矩阵为单位矩阵
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  //关节角索引
  int qi=0;
/*

*/
  for(const auto& link : c)
  {
      //先乘origin的固定偏移
      T = T* originTransform(link.xyz,link.rpy);//装到位置上
      //如果不是固定关节
      if(!link.fixed)
      {
        T = T * Eigen::AngleAxisd(q[qi],link.axis);//绕自己的轴转
        qi++;//一共5个，对应5个关节，++取下一个的角度
      }

      //保存当前这一段连杆相对于基座的总位姿
      out.push_back(T);//返回每一节的位置
  }

  return out;
}

// 已经写好，不用改：取最后一个连杆的位置   c关节角，q关节角度
inline Eigen::Vector3d tcp(const std::vector<Link>& c, const std::vector<double>& q)
{
  const auto frames = fkChain(c, q);
  if (frames.empty()) return Eigen::Vector3d::Zero();
  return frames.back().translation();//即末端xyz
  /*
`frames.back()`：拿到 `frames` 里**最后一个元素**
对照你的 chain 表，最后一个 link 就是 `sixth_to_tool_tcp`，也就是工具端点 TCP 的位姿（Isometry3d）
`.translation()`：是 `Isometry3d` 的成员函数，**从这个位姿里面提取平移 xyz 部分**，扔掉旋转，只返回坐标  
  */
}

// ---------------------------------------------------------------------------
// 函数 3：数值雅可比（3 行 x 5 列）
//
// 这一步干什么：
//   对每个关节 j：
//       让第 j 个角度 +h，算出位置 p_plus
//       让第 j 个角度 -h，算出位置 p_minus
//       J 的第 j 列 = (p_plus - p_minus) / (2h)
//
// 提示：
//   - Eigen::MatrixXd J(3, n);  然后 J.col(j) = ...
//   - 复制一份 q 再改：std::vector<double> qp = q;
//   - 这里用的是 tcp(c, qp) 这个已经写好的函数
// ---------------------------------------------------------------------------
inline Eigen::MatrixXd jacobian(const std::vector<Link>& c, const std::vector<double>& q, double h = 1e-6)
{
  // TODO 3
  size_t n=q.size();
  //创建3行（xyz）
  Eigen::MatrixXd J(3,static_cast<Eigen::Index>(n));

  //逐个关节计算偏导数
  for(size_t j = 0;j<n;++j)
  {
    //副质量分角度数组
    std::vector<double> q_plus = q;
    std::vector<double> q_minus = q;

    q_plus[j] += h;
    q_minus[j] -= h;

    //计算正负偏移的末端位置
    Eigen::Vector3d p_plus = tcp(c,q_plus);
    Eigen::Vector3d p_minus = tcp(c,q_minus);

    //计算雅可比矩阵的第j列
    /*
    后面一部分 (p_plus - p_minus) / (2.0 * h) 是数值微分公式，计算末端位置对第 j 个关节角度的偏导数
    J.col(static_cast<Eigen::Index>(j)) = ... 这行代码的意思是把计算出来的偏导数向量放到雅可比矩阵 J 的第 j 列
    static_cast<Eigen::Index>(j) 是类型转换，把 size_t 类型的 j 转换成 Eigen::Index 类型，确保索引类型匹配
    */
    J.col(static_cast<Eigen::Index>(j)) = (p_plus - p_minus) / (2.0 * h);
  }

  return J;
}


struct IKResult
{
  bool ok = false;          //解出来没有
  std::vector<double> q;    //解出来的关节角
  double error = 0.0;       //最终解出来的误差
  int iterations = 0;        //用了几次迭代
};

struct PlanResult
{
  bool ok = false;
  std::vector<std::vector<double>> path;
  int failed_step = -1;                                    //死在第几步，-1表示没失败
  Eigen::Vector3d failed_point = Eigen::Vector3d::Zero();  //死在哪个点，`Eigen::Vector3d::Zero()`：Eigen 静态成员函数，**直接返回一个 [0, 0, 0] 的 Vector3d**
  double error = 0.0;  //失败时差多少米
};


// ---------------------------------------------------------------------------
// 函数 4：逆解（阻尼最小二乘）
//
// 这一步干什么（重复直到误差足够小或次数用完）：
//   1) p = tcp(c, q)
//   2) e = target - p
//   3) 如果 e 的长度 < tol，成功，返回 q
//   4) J = jacobian(c, q)
//   5) dq = J^T * (J*J^T + lambda^2 * I)^(-1) * e
//   6) q = q + dq，并把每个角夹到 ±89°
//   失败就返回最后一次的 q
//
// 提示：
//   - 求逆：Eigen 里写 (J*J.transpose() + lam*lam*I).ldlt().solve(e)
//   - 单位矩阵：Eigen::Matrix3d::Identity()
//   - 夹住范围：std::max(-lim, std::min(lim, v))
// ---------------------------------------------------------------------------
inline IKResult solveIKEx(const std::vector<Link>& c, const Eigen::Vector3d& target,
                          const std::vector<double>& seed,
                          double tol = 1e-3, int max_iter = 100)
{
  //初始关节角，以传入的seed作为迭代起点
  std::vector<double> q = seed;

  IKResult result;
  double best_err = 1e9;
  std::vector<double> best_q = q;
  
  //角度限位
  const double PI = std::acos(-1.0);
  const double angle_limit = 89.0 *PI / 180.0;

  //阻尼系数
  const double lambda = 0.05;

  //迭代求解
  for(int iter = 0;iter <max_iter;++iter)
  {
    //当前关节角对应的TCP位置
    Eigen::Vector3d p = tcp(c,q);

    //计算误差：目标减当前
    Eigen::Vector3d e = target - p;

    if(e.norm() <best_err)
    {
      best_err = e.norm();
      best_q = q;
    }

    //如果误差足够小，返回当前关节角
    if (e.norm() < tol)
    {
      result.ok = true;
      result.q = q;
      result.error = e.norm();
      result.iterations = iter;

      return result;
    }

    //计算雅可比矩阵
    /*
    - 调用之前写好的 `jacobian` 函数，算出当前关节角度下的位置雅可比
    - 类型：`Eigen::MatrixXd` 动态大小矩阵
    - 维度：**3 行（x/y/z） × 5 列（5 个活动关节）**
    - 物理意义：第 j 列代表 “第 j 个关节转 1 弧度，末端 xyz 分别移动多少”
    */
    Eigen::MatrixXd J = jacobian(c,q);

    //阻尼最小二乘法求解关节角增量 dq = J^T * (J*J^T + λ²I)⁻¹ * e
    /*
    - `J.transpose()`：矩阵转置，把 3×5 的 J 变成 5×3
    - `J * J.transpose()`：矩阵乘法，3×5 × 5×3 = **3×3 方阵**
    - 类型：`Eigen::Matrix3d` 固定大小的 3×3 双精度矩阵
    - 对应公式里的 JJT
    */
    Eigen::Matrix3d JJt = J*J.transpose();
    /*
    - `lambda * lambda`：就是公式里的 λ²
    - `Eigen::Matrix3d::Identity()`：3×3 单位矩阵，对角线全是 1，其余全是 0
    - 整句：生成阻尼项矩阵 λ²I，维度也是 3×3，和 JJt 同尺寸，可以直接相加
    */
    Eigen::Matrix3d damp_term = lambda * lambda * Eigen::Matrix3d::Identity();

    //用LDLT分解求解线性方程组
    /*
    1. **`JJt + damp_term`**
       两个 3×3 矩阵相加，得到总矩阵A=JJT+λ²I ，维度还是 3×3。
2. **`.ldlt()`**
对矩阵 A 做 **LDLT 分解**。
   - 白话：把对称正定矩阵拆成 “下三角矩阵 + 对角矩阵” 的形式，是专门用来快速解线性方程组的算法
   - 为什么能用：`JJ^T` 本身是半正定的，加了阻尼项之后一定是正定矩阵，完美符合 LDLT 的使用条件
   - 为什么不用 `.inverse()` 直接求逆：
   直接求逆计算量大、数值不稳定，接近奇异时很容易出 NaN；LDLT 分解求解是 Eigen 官方推荐的标准写法，更快、更稳，数学上等价于 “求逆再相乘”。
3. **`.solve(e)`**
解线性方程组 Ax=e，求 x。
   - 输入 `e` 是 3 维误差向量（目标 - 当前位置）
   - 输出 `rhs` 是 3 维向量，对应公式里的 \((\boldsymbol{J}\boldsymbol{J}^T + \lambda^2 \boldsymbol{I})^{-1} \boldsymbol{e}\)

> 
> 一句话总结这一行：算出了 “末端空间的修正量”，接下来要把它映射回关节空间。
    */

    Eigen::Vector3d rhs = (JJt + damp_term).ldlt().solve(e);

    /*
    - `J.transpose()`：J 的转置，5×3
    - `rhs`：3 维向量
    - 矩阵乘法：5×3 × 3×1 = **5 维向量**
    - 结果 `dq`：5 个关节的角度增量，每个元素对应一个关节这一步该转多少弧度
    - 对应公式里完整的 J^T * (JJ^T + λ²I)⁻¹ * e
    到这里，阻尼最小二乘的核心计算就完成了，得到了这一步关节该怎么转。
    */ 
    Eigen::VectorXd dq = J.transpose() * rhs;

    //更新关节角，并夹住范围
    for(size_t i=0;i<q.size();++i)
    {
      q[i] +=dq(static_cast<Eigen::Index>(i));//更新角度
      /*
      这是 C++ 里经典的 “夹在两个值之间” 的写法，对应注释里 “把每个角夹到 ±89°”：
      1. 内层 `std::min(angle_limit, q[i])`：如果角度超过 89°，就取 89°，防止超出上限
      2. 外层 `std::max(-angle_limit, 结果)`：如果角度低于 - 89°，就取 - 89°，防止超出下限
      最终效果：角度永远被限制在 `[-89°, +89°]` 区间内，超出就卡在边界上，避免解出物理上转不到的角度。
      */
      q[i] = std::max(-angle_limit,std::min(angle_limit,q[i]));
    }
}
  // 如果达到最大迭代次数仍未收敛，返回最后一次的 q
  result.ok = false;
  result.q = best_q;
  result.error = best_err;
  result.iterations = max_iter;
  return result;
}

inline std::vector<double> solveIK(const std::vector<Link>& c, const Eigen::Vector3d& target,
                                   const std::vector<double>& seed,
                                   double tol = 1e-3, int max_iter = 100)
{
  return solveIKEx(c, target, seed, tol, max_iter).q;
}

// ---------------------------------------------------------------------------
// 函数 5：从上方点沿直线下降到目标点
//
// 这一步干什么：
//   above = target + (0, 0, approach)
//   q_above = solveIK(above)
//   把 above 到 target 之间分成 N 段（N = approach / step）
//   对每一段：
//       用上一段的关节角当起点，解这一段的点
//       把解出来的 q 存进路径
//   返回整条路径
//
// 提示：
//   - 分段的写法：for (int i = 0; i <= n; ++i) { double s = i / (double)n; ... }
//   - 线上的点：p = above + (target - above) * s
//   - 每段都用上一段的结果当 seed，才能保证姿态连续
// ---------------------------------------------------------------------------
inline PlanResult planDescentEx(const std::vector<Link>& c,
                                                    const Eigen::Vector3d& target,
                                                    const std::vector<double>& start,
                                                    double approach = 0.06,
                                                    double step = 0.003)
{
  //计算目标点正上方预接近点
  Eigen::Vector3d above = target + Eigen::Vector3d(0,0,approach);
  //计算分段数
  int n = std::max(1,static_cast<int>(std::round(approach / step)));//至少分1段
  std::vector<double> q_prev = start;////上一个点的关节角度，初始为 start

  //存放整条路径
  /*
  `std::vector<T>` 是 C++ 标准库的**动态数组容器**，尖括号 `<T>` 里写「数组里每个元素的类型」。
   - `std::vector<double>` = 元素是 `double` 的一维动态数组
   - 对应物理含义：**一个路径点的全部关节角度**
  */
//std::vector<std::vector<double>> path;//如`path[0][2]`：第 0 个点的第 2 个关节的角度数值（单位弧度
  PlanResult result;  



  //沿直线下降到目标点
  for(int i=0;i<=n;++i)
  {
    //插值系数s 【0,1】,s=0对应上方起点s=1对应终点
    double s=static_cast<double>(i) / n;
    //线性插值计算当前路径三维坐标
    Eigen::Vector3d p = above + (target -above) *s;

    //以上一个点为初值，求解当前点你运动
    IKResult r = solveIKEx(c, p, q_prev);
    if (!r.ok)
    {
      result.ok = false;
      result.failed_step = i;
      result.failed_point = p;
      result.error = r.error;
      return result;
    }

    result.path.push_back(r.q);
    q_prev = r.q;
  }

  result.ok = true;
  return result;
}

inline std::vector<std::vector<double>> planDescent(const std::vector<Link>& c,
                                                    const Eigen::Vector3d& target,
                                                    const std::vector<double>& start,
                                                    double approach = 0.06,
                                                    double step = 0.003)
{
  return planDescentEx(c, target, start, approach, step).path;
}

}