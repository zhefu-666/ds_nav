#pragma once

#include <cstddef>
#include <cstdint>

namespace ns_com::rmul
{
// STM32 -> 导航；多字节字段小端。
struct StatusPacket
{
  static constexpr std::size_t kSize = 21;
  static constexpr std::uint8_t kHeader = 0x6D;

  std::uint8_t header = kHeader;           // 帧头固定 0x6D
  std::uint8_t sequence = 0;               // 聚合帧序号，255 后回绕到 0
  std::uint8_t game_type = 0;              // 0x0001 低四位，RMUL 3V3 为 4
  std::uint16_t stage_remain_s = 0;        // 0x0001 当前阶段剩余秒数
  std::uint8_t game_progress = 0;          // 0x0001 高四位，比赛中为 4
  std::uint16_t current_hp = 0;            // 0x0201 当前血量，原始值
  std::uint16_t maximum_hp = 0;            // 0x0201 最大血量，原始值
  std::uint8_t robot_id = 0;               // 0x0201 本车 ID
  std::uint8_t chassis_power_enabled = 0;  // 0x0201 底盘电源输出位，0 或 1
  std::uint16_t zone_state_and_rfid = 0;   // 低 12 位为控制区状态，高 4 位为本车 RFID
  std::uint16_t ally_control_degree = 0;   // 0x0003 己方控制度
  std::uint16_t enemy_control_degree = 0;  // 0x0003 对方控制度
  std::uint8_t lifter_position = 0;        // 0 抬升到位，1 下降到位，2 升降途中
  std::uint16_t checksum = 0;              // 帧尾 CRC16，覆盖字节 0–18
} __attribute__((packed));

static_assert(sizeof(StatusPacket) == StatusPacket::kSize);
static_assert(offsetof(StatusPacket, zone_state_and_rfid) == 12);
static_assert(offsetof(StatusPacket, lifter_position) == 18);
static_assert(offsetof(StatusPacket, checksum) == 19);
}  // namespace ns_com::rmul
