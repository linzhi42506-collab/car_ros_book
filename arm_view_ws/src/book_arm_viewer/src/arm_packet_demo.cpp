// 第09课：根据旧驱动的六舵机报文格式，离线生成字节。
#include "arm_protocol.hpp"
#include <array>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>



int main()
{
  // 纯数字编码示例！1500 不能据此当作真实机械臂的安全归零位置。
  const std::array<int, 6> positions = {{1500, 1500, 1500, 1500, 1500, 1500}};
  const int duration_ms = 2000;
  try {
    const std::vector<std::uint8_t> packet = buildSixServoPacket(positions, duration_ms);
    std::cout << "离线报文，共 " << packet.size() << " 字节；未发送到设备\n";
    //// 逐字节以十六进制格式打印
    for (std::uint8_t byte : packet) {
      std::cout << std::uppercase << std::hex << std::setw(2)
                << std::setfill('0') << static_cast<unsigned int>(byte) << ' ';
    }
    std::cout << '\n';
  }
  //如果参数不合法（比如时长为 0、舵机位置超出 500~2500），`buildSixServoPacket` 会抛出异常，这里会捕获到。
  catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
  return 0;
}
