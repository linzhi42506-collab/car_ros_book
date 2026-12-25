// 04_struct_point.cpp —— 第 3 课练习 1
// 编译：cd ~/car_ros_book/study && make 04
// 运行：./bin/04_struct_point
//
// 要求：读 5 个点，输出距离最远的两个点下标（从 0 开始）和距离（2 位小数）。
// 输入示例：
// 0 0
// 1 0
// 0 1
// 3 4
// 0 0
// 输出示例：
// farthest: 0 and 3, distance=5.00
//
// 先自己写，卡住再看 answers/03_结构体与多文件_答案.md。

#include <cmath>
#include <iomanip>
#include <iostream>

struct Point
{
    double x;
    double y;
};

// TODO 1: 计算两点距离
double dist(const Point& a, const Point& b)
{
    // 提示：sqrt((a.x-b.x)*(a.x-b.x) + (a.y-b.y)*(a.y-b.y))
    return 0.0;
}

int main()
{
    Point pts[5];

    std::cout << "请输入 5 个点（每行 x y）：\n";
    for (int i = 0; i < 5; ++i)
    {
        std::cin >> pts[i].x >> pts[i].y;
    }

    // TODO 2: 找距离最远的一对
    int best_i = 0;
    int best_j = 1;
    double best_d = 0.0;

    // 提示：两层循环 i=0..4, j=i+1..4
    // 如果 dist(pts[i], pts[j]) > best_d，更新 best_i/best_j/best_d

    std::cout << "farthest: " << best_i << " and " << best_j
              << ", distance=" << std::fixed << std::setprecision(2)
              << best_d << "\n";

    return 0;
}