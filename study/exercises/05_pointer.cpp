// 05_pointer.cpp —— 第 4 课练习
// 编译：cd ~/car_ros_book/study && make 05
// 运行：./bin/05_pointer
//
// 先自己写，卡住再看 answers/04_指针与内存_答案.md。

#include <iostream>

// 练习 1：用指针遍历求和，函数体内不能出现 a[i]
int sum_ptr(const int* a, int n)
{
    // TODO：用 const int* p = a; ++p; *p
    return 0;
}

// 练习 2：返回最大元素的地址；n<=0 返回 nullptr
const int* max_ptr(const int* a, int n)
{
    // TODO：先判空/长度，再遍历比较
    return nullptr;
}

int main()
{
    std::cout << "=== 练习 1：sum_ptr ===\n";
    int a[5] = {1, 2, 3, 4, 5};
    std::cout << "sum=" << sum_ptr(a, 5) << "  (期望 15)\n";

    std::cout << "\n=== 练习 2：max_ptr ===\n";
    const int* pmax = max_ptr(a, 5);
    if (pmax != nullptr)
    {
        std::cout << "max=" << *pmax
                  << " index=" << (pmax - a)
                  << "  (期望 max=5 index=4)\n";
    }
    else
    {
        std::cout << "max_ptr returned nullptr\n";
    }

    std::cout << "\n=== 练习 3：动态数组 ===\n";
    int n = 0;
    std::cout << "请输入 n：\n";
    std::cin >> n;

    if (n <= 0)
    {
        std::cout << "error\n";
        return 0;
    }

    // TODO：new int[n]，读 n 个数，求和，delete[]，输出 sum=...
    // 提示：不要忘记 delete[]，并且 delete 后置 nullptr

    return 0;
}