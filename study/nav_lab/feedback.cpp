// 离线练习。先只改下面的函数，主程序负责读文件和核对答案。
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

bool missingRaw(int raw_delta, int odom_delta)
{
    // TODO 当这一周期没有新增原始里程计消息，但有新增融合里程计消息时返回 true。
    // 下面这一行是占位，第一次运行会有测试失败。
    return false;
}

// 读到这里就可以先去运行，下面的部分以后再拆开学。
struct Sample
{
    std::string time;
    double interval_s;
    int raw_delta;
    int odom_delta;
};

bool checkFile(const char* path, int expected_rows, int expected_hits)
{
    std::ifstream input(path);
    std::string line;
    if (!std::getline(input, line) || line != "time\tinterval_s\traw_delta\todom_delta") {
        std::cerr << "请在 study/nav_lab 里运行，检查文件和表头 " << path << '\n';
        return false;
    }
    int rows = 0, hits = 0;
    double seconds = 0;
    std::string first = "无";
    while (std::getline(input, line)) {
        std::istringstream row(line);
        Sample s{};
        if (!(row >> s.time >> s.interval_s >> s.raw_delta >> s.odom_delta)) {
            std::cerr << path << " 第 " << rows + 2 << " 行无法读取\n";
            return false;
        }
        ++rows;
        if (missingRaw(s.raw_delta, s.odom_delta)) {
            if (hits == 0) first = s.time;
            ++hits;
            seconds += s.interval_s;
        }
    }
    bool ok = rows == expected_rows && hits == expected_hits;
    std::cout << (ok ? "通过 " : "待检查 ") << path << "  共 " << rows
              << " 行，命中 " << hits << " 行，预期 " << expected_hits
              << " 行，首次命中的采样时刻 " << first << "，命中周期合计 "
              << std::fixed << std::setprecision(3) << seconds << " 秒\n";
    return ok;
}

int main()
{
    struct Case { int raw, odom; bool expected; };
    const Case tests[] = {{70, 45, false}, {0, 33, true}, {0, 0, false},
                          {5, 0, false}, {0, 1, true}, {1, 99, false}};
    int passed = 0;
    for (const auto& t : tests) {
        if (missingRaw(t.raw, t.odom) == t.expected) ++passed;
        else std::cout << "待检查  输入 (" << t.raw << ", " << t.odom
                       << ") 应返回 " << std::boolalpha << t.expected << '\n';
    }
    std::cout << "小测试通过 " << passed << "/6\n";
    bool nov2 = checkFile("watch_1102.tsv", 2264, 666);
    bool nov3 = checkFile("watch_1103.tsv", 879, 0);
    return (passed == 6 && nov2 && nov3) ? 0 : 1;
}
