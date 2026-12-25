#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <vector>

inline std::vector<std::uint8_t> buildSixServoPacket(
  const std::array<int, 6> &positions, int duration_ms)
{
  if (duration_ms < 1 || duration_ms > 65535) {
    throw std::invalid_argument("?????? 1~65535");
  }
  for (int position : positions) {
    if (position < 500 || position > 2500) {
      throw std::invalid_argument("???????? 500~2500");
    }
  }

  std::vector<std::uint8_t> packet;
  packet.push_back(0x55);
  packet.push_back(0x55);
  packet.push_back(0x17);
  packet.push_back(0x03);
  packet.push_back(0x06);
  packet.push_back(static_cast<std::uint8_t>(duration_ms & 0xFF));
  packet.push_back(static_cast<std::uint8_t>((duration_ms >> 8) & 0xFF));
  for (std::size_t i = 0; i < positions.size(); ++i) {
    packet.push_back(static_cast<std::uint8_t>(i + 1));
    packet.push_back(static_cast<std::uint8_t>(positions[i] & 0xFF));
    packet.push_back(static_cast<std::uint8_t>((positions[i] >> 8) & 0xFF));
  }
  return packet;
}

inline std::vector<std::uint8_t> buildSingleServoPacket(
  int id, int position, int duration_ms)
{
  if (id < 1 || id > 6) {
    throw std::invalid_argument("舵机编号须为1~6");
  }

  if (position < 500 || position > 2500) {
    throw std::invalid_argument("位置数值须为500~2500");
  }

  if (duration_ms < 1 || duration_ms > 65535) {
    throw std::invalid_argument("动作时间须为1~65535毫秒");
  }

  const std::vector<std::uint8_t> packet = {
    0x55, 0x55,
    0x08,
    0x03,
    0x01,
    static_cast<std::uint8_t>(duration_ms & 0xFF),
    static_cast<std::uint8_t>((duration_ms >> 8) & 0xFF),
    static_cast<std::uint8_t>(id),
    static_cast<std::uint8_t>(position & 0xFF),
    static_cast<std::uint8_t>((position >> 8) & 0xFF)
  };

  return packet;
}
