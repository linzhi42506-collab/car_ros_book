// 01b_pointer_ref.cpp —— 指针 vs 引用补丁练习
// 编译：cd ~/car_ros_book/study && make 01b
// 运行：./bin/01b_pointer_ref
//
// 先自己做，卡住再看 answers/01b_指针与引用_答案.md。

#include <iostream>

// 练习 2：修好 swap_ref
// 要求：用 int c = a; 不要用 int& c = a;
void swap_ref_fixed(int& a, int& b)
{
    // TODO
}

// 练习 3：修好 min_max
// 要求：*min_value = a[0]; 并加 n<=0/nullptr 保护
void min_max_fixed(const int* a, int n, int* min_value, int* max_value)
{
    // TODO
}

// 练习 4：指针版 +1
void add_one_ptr(int* p)
{
    // TODO：先判空，再 ++(*p)
}

// 练习 4：引用版 +1
void add_one_ref(int& r)
{
    // TODO：++r
}

int main()
{
    std::cout << "=== 练习 1：地址关系 ===\n";
    int x = 10;
    int& r = x;
    int* p = &x;

    std::cout << "&x = " << &x << "\n";
    std::cout << "&r = " << &r << "\n";
    std::cout << "p  = " << p << "\n";
    std::cout << "&p = " << &p << "\n";
    std::cout << "问题：哪些相等？为什么 &p 和 p 不一样？\n";

    std::cout << "\n=== 练习 2：swap_ref_fixed ===\n";
    int a = 1, b = 2;
    swap_ref_fixed(a, b);
    std::cout << "a=" << a << " b=" << b << "  (期望 2 1)\n";

    std::cout << "\n=== 练习 3：min_max_fixed ===\n";
    int arr[5] = {3, 1, 5, 2, 4};
    int mn = 0, mx = 0;
    min_max_fixed(arr, 5, &mn, &mx);
    std::cout << "min=" << mn << " max=" << mx << "  (期望 1 5)\n";

    std::cout << "\n=== 练习 4：add_one ===\n";
    int v = 5;
    add_one_ptr(&v);
    std::cout << "after add_one_ptr: v=" << v << "  (期望 6)\n";
    add_one_ref(v);
    std::cout << "after add_one_ref: v=" << v << "  (期望 7)\n";
    add_one_ptr(nullptr);   // 不应崩溃
    std::cout << "add_one_ptr(nullptr) 安全返回\n";

    std::cout << "\n=== 练习 5：预测输出 ===\n";
    int y = 1;
    int& rr = y;
    rr = 2;
    int* pp = &y;
    *pp = 3;
    std::cout << y << " " << rr << " " << *pp << "\n";
    std::cout << "先写预测，再运行对照。\n";

    return 0;
}