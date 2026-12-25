// 02_array_stats.cpp —— 第 2 课练习 1
// 编译：cd ~/car_ros_book/study && make 02
// 运行：./bin/02_array_stats
//
// 要求：读 10 个整数，输出 sum、avg（2 位小数）、max、min。
// 先自己写，卡住再看 answers/02_数组与字符串_答案.md。

#include <iomanip>
#include <iostream>

int main()
{
    int a[10];

    std::cout << "请输入 10 个整数：\n";
    for (int i = 0; i < 10; ++i)
    {
        std::cin >> a[i];
    }

    // TODO 1: 求 sum
    int sum = 0;

    // TODO 2: 求 max，初始值用 a[0]
    int max_value = a[0];

    // TODO 3: 求 min，初始值用 a[0]
    int min_value = a[0];

    // TODO 4: 遍历数组，更新 sum/max/min
    // 提示：
    // for (int i = 0; i < 10; ++i)
    // {
    //     sum += a[i];
    //     if (a[i] > max_value) max_value = a[i];
    //     if (a[i] < min_value) min_value = a[i];
    // }

    // TODO 5: 计算 avg（注意整数除法）
    double avg = 0.0;

    std::cout << "sum=" << sum << "\n";
    std::cout << "avg=" << std::fixed << std::setprecision(2) << avg << "\n";
    std::cout << "max=" << max_value << "\n";
    std::cout << "min=" << min_value << "\n";

    return 0;
}