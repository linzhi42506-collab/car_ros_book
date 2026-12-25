# 第31课：Eigen 到底是什么 + planDescent 的原理

> 你说"提示里的代码我都不知道是做什么的，代码库是什么也不清楚"。
> 这一课不讲新算法，只讲**你正在用的这些名字，在数学上到底是什么东西**。

---

## 1. 你贴的这段代码：是对的

```cpp
std::vector<double> q_current = solveIK(c, p, q_prev);
path.push_back(q_current);
q_prev = q_current;
```

三行各干一件事，全对：

| 行 | 干什么 | 为什么这么写 |
|---|---|---|
| `solveIK(c, p, q_prev)` | 解出"到达 p 点的关节角" | 第 3 个参数是**起点**，从上一次的解出发 |
| `path.push_back(q_current)` | 把这次解出来的 5 个角存进路径 | 路径就是"一串关节角" |
| `q_prev = q_current` | 把这次的解变成下次的起点 | 这叫**种子（seed）**，保证姿态连续 |

`q_prev = q_current` 这一行是整个函数里最关键的一行。没有它，每一段都会从头乱解，机械臂会跳。

---

## 2. 下一步：补 4 样东西（在循环之前）

你现在只有循环**里面**，缺循环**前面**和循环**本身**：

```text
① above = target + (0, 0, approach)        ← 目标点正上方 6 cm
② q_prev = solveIK(c, above, start)        ← 先解上方点
③ path.push_back(q_prev)                   ← 把它作为第 0 个点
④ n = ceil(approach / step)                ← 要分几段（20 段）
   for (i = 1; i <= n; ++i) {
       s = i / (double)n                    ← 0 → 1 的比例
       p = above + (target - above) * s     ← 这一段的点
       ...（你写好的那三行）
   }
```

四个空缺，每个都只用到两种运算：`Eigen::Vector3d` 的**加法**和**数乘**。

```cpp
Eigen::Vector3d above = target + Eigen::Vector3d(0, 0, approach);
Eigen::Vector3d p = above + (target - above) * s;
```

补完之后跑：

```bash
cd ~/car_ros_book/practice_arm/learn
make && ./test_core
```

`5 / 5b / 5c` 应该一起变绿。

---

## 3. 流程图

![planDescent 流程](car_ros_book/practice_arm/docs_plan.png)

图里的数字是真的：我用参考实现跑了一遍 `target = (0.40, 0, 0.05)`，
上方点 `z = 0.11`，分成 20 段，最后一点落在 `(0.400, 0, 0.050)`。

---

## 4. "代码库"到底是什么

一句话：**别人写好的一堆函数，你 `#include` 进来就能直接叫名字用。**

```cpp
#include <Eigen/Geometry>     // ← 把 Eigen 这个"工具箱"搬进来
```

`Eigen` 是一个**只有头文件**的 C++ 数学库，专门做矩阵、向量、坐标变换。
它不用安装、不用链接，`#include` 之后就能写 `Eigen::Vector3d`、`Eigen::Matrix3d`。

类比：

| 概念 | 类比 |
|---|---|
| `#include` | 把工具箱搬到桌上 |
| `Eigen::` | 工具箱的名字（避免和别人的工具重名） |
| `Vector3d` | 箱子里的一把"三维向量"工具 |
| `.norm()` | 这把工具自带的一个按钮："算长度" |

**你不需要记住所有工具**，只要记住你现在用的这 6 个。

---

## 5. Eigen 里你正在用的 6 个对象

### ① `Eigen::Vector3d` —— 三维向量 / 一个点

```cpp
Eigen::Vector3d p(0.1, 0.2, 0.3);
p.x()   p.y()   p.z()      // 取分量
(p - q).norm()             // 两点距离
p + q                      // 向量加法
p * 2.0                    // 数乘
```

数学上就是 $\begin{bmatrix}x\\y\\z\end{bmatrix}$。

### ② `Eigen::Matrix3d` —— 3×3 矩阵（旋转）

```cpp
Eigen::Matrix3d R;
R = A * B;                 // 矩阵相乘
R * p                      // 用旋转矩阵转一个点
```

数学上就是 $\begin{bmatrix}r_{11}&r_{12}&r_{13}\\ \cdots\end{bmatrix}$，用来表示"绕原点旋转"。

### ③ `Eigen::AngleAxisd` —— 轴角（绕某根轴转多少）

```cpp
Eigen::AngleAxisd(角度, 轴向量)      // 构造一个"旋转"
.toRotationMatrix()                  // 变成 3×3 矩阵
```

这是 URDF 关节最自然的表达方式：**一根轴 + 一个角度**。
`Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitZ())` 就是"绕 z 轴转 0.5 弧度"。

### ④ `Eigen::Matrix4d` —— 4×4 齐次矩阵

数学上是：

$$
T=\begin{bmatrix} R_{3\times3} & t_{3\times1}\\ 0\ 0\ 0 & 1\end{bmatrix}
$$

**为什么不用 3×3？** 因为 3×3 只能表示旋转，装不下平移。
加一维之后，"旋转 + 平移"可以合成一个矩阵，连乘就表示"连续做多次变换"。

### ⑤ `Eigen::Isometry3d` —— 专表示"刚体变换"的 4×4

和 `Matrix4d` 数值上一样，但**接口更好用**：

```cpp
Eigen::Isometry3d T = Eigen::Isometry3d::Identity();  // 单位变换（什么都不做）
T.linear()      = R;        // 左上 3×3（旋转）
T.translation() = xyz;      // 最后一列（平移）
T * p                       // 把一个点变过去
```

`Isometry` 的意思是"保长度的变换"——只旋转和平移，不缩放不变形。机械臂的每个关节就是这种变换。

### ⑥ `.block<>` 和 `.ldlt().solve()`

```cpp
T.block<3,3>(0,0) = R;      // 框出"从第 0 行第 0 列开始的 3×3"，赋值
T.block<3,1>(0,3) = xyz;    // 框出"从第 0 行第 3 列开始的 3×1"
```

```cpp
(J * J.transpose() + lam*lam*I).ldlt().solve(e)
```

这一串是"解线性方程组 $Ax=b$"：`ldlt()` 是分解方法，`solve(e)` 是求解。
你不用管它内部怎么算，只要知道 **输入一个矩阵和一个向量，输出 $x$**。

---

## 6. 原理：为什么要这么绕

### 6.1 为什么每个关节是一个 4×4

一个关节做了两件事：

1. **装在某个位置**（平移 `xyz` + 转角 `rpy`）→ 一个 4×4；
2. **绕自己的轴转**（角度 `q`）→ 又一个 4×4。

两个乘起来，就是这个关节对整条链的贡献：

```text
T_关节 = T_安装 × T_旋转
```

### 6.2 为什么是连乘

```text
T_末端 = T1 × T2 × T3 × T4 × T5 × T6
```

因为每次变换都是**在已经变过的坐标系里**再做一次。
就像你站在原点，先走到 A，再以 A 为起点走到 B——最终位置是两段位移的"复合"，矩阵乘法就是这个复合。

**顺序不能反**：`T1 × T2` 和 `T2 × T1` 是两件不同的事。

### 6.3 为什么先到"上方点"

如果直接从当前位置冲向抓取点：

- 起点和终点可能在**机械臂的另一侧**，中间会扫过障碍；
- 逆解可能给出一个"翻过去"的解，关节突变。

先到正上方 6 cm，是为了让下降这一段**只走直线、姿态不翻**。

### 6.4 为什么每段用上一段的解当种子

逆解是**迭代**的：从一个初始角度出发，一点点修正。

- 如果每段都从"零点"出发，20 段可能解出 20 个姿态完全不同的解 → 机械臂抽搐；
- 如果每段都从"上一段的结果"出发，解会**贴着上一个解**走 → 姿态连续。

这就是 `q_prev = q_current` 的意义。

---

## 7. 用真实数字走一遍

`target = (0.40, 0.00, 0.05)`，`approach = 0.06`，`step = 0.003`：

| 步骤 | 数值 |
|---|---|
| above | `(0.400, 0.000, 0.110)` |
| q_above | `[0.013, 0.963, -0.944, -0.579, 0.000]`，误差 0.03 mm |
| n | `20` |
| i=1，z=107 mm | `q = [0.013, 0.980, -0.940, -0.570, 0.000]` |
| i=11，z=77 mm | `q = [0.013, 1.159, -0.894, -0.468, 0.000]` |
| i=20，z=50 mm | `q = [0.013, 1.339, -0.828, -0.358, 0.000]` |
| 最后 TCP | `(0.400, -0.000, 0.050)` |

看第二列：**只有第 2、3、4 个关节在变**，第 1 个（方位角）几乎不动，第 5 个（腕部滚转）完全是 0。

这说明：

- 目标在正前方，所以方位角不用转；
- 5 轴臂解位置时，最后一个关节是"自由"的，解里就保持 0。

**这就是"冗余自由度"**：5 个关节只有 3 个约束（x、y、z），多出来的 2 个可以让姿态更舒服，也可以保持不动。

---

## 8. 现在做

1. 按第 2 节补 4 样东西（`above`、`q_prev`、`push_back`、`n` 和 `for`）；
2. `make && ./test_core`；
3. 5 / 5b / 5c 全绿，就回到 `sim_ws`：

```bash
cd ~/car_ros_book/sim_ws
colcon build --packages-select arm_planner
source install/setup.bash
ros2 launch arm_planner plan_demo.launch.py
```

RViz2 里机械臂走的那条路线，就是你自己写出来的。