// 03_string.cpp —— 第 2 课练习 2
// 编译：cd ~/car_ros_book/study && make 03
// 运行：./bin/03_string
//
// 要求：读一个不含空格的字符串，输出：
// len=5
// reverse=olleh
// palindrome=no
//
// 先自己写，卡住再看 answers/02_数组与字符串_答案.md。

#include <algorithm>
#include <iostream>
#include <string>

// 判断回文：正着读和反着读一样
// 例如 "level" -> true, "hello" -> false
bool is_palindrome(const std::string& s)
{
    // TODO 1: 用双指针 i/j，从两端向中间比较
    // 提示：
    // int i = 0;
    // int j = static_cast<int>(s.size()) - 1;
    // while (i < j) { if (s[i] != s[j]) return false; ++i; --j; }
    // return true;
    return false;
}

int main()
{
    std::string s;
    std::cout << "请输入一个不含空格的字符串：\n";
    std::cin >> s;

    // TODO 2: 输出长度
    std::cout << "len=" << s.size() << "\n";

    // TODO 3: 反转并输出
    std::string reversed = s;
    // std::reverse(reversed.begin(), reversed.end());
    std::cout << "reverse=" << reversed << "\n";

    // TODO 4: 输出回文判断
    std::cout << "palindrome=" << (is_palindrome(s) ? "yes" : "no") << "\n";

    return 0;
}