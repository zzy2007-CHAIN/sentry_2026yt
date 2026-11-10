/**
 * @file robot_angle_protocol.h
 * @brief 双板反馈布局；0x114 发送本文件的底盘反馈，0x115 命令定义见 robot_def.h。
 */
#pragma once
#include <cstdint>
#include <cstddef>
#include <type_traits>

// 底盘反馈携带此版本号，两板必须一致；版本 4 增加实际角速度 rec_omega。
inline constexpr uint16_t ROBOT_ANGLE_PROTOCOL_VERSION = 4U;

// 旧姿态结构保留兼容，当前 0x115 不发送它；世界角度单位为 deg。
struct Gimbal_Angle_Data_s
{
    float yaw;   ///< CAN data[0..3]，deg
    float pitch; ///< CAN data[4..7]，deg
};

// 0x114 通过 CanComm 分包传输；两板字段顺序和类型必须一致，预留同步字段当前未使用。
struct Chassis_Upload_Data_s
{
    uint16_t rest_heat;
    uint16_t shooter_heat_limit;
    uint8_t shooter_barrel_cooling_value;
    uint8_t robot_level;
    uint8_t reference_online_state;
    uint8_t robot_color;
    int16_t rec_vx; // 底盘坐标系实际 x 方向速度，mm/s。
    int16_t rec_vy; // 底盘坐标系实际 y 方向速度，mm/s。
    uint16_t bullet_speed;
    uint16_t protocol_version = ROBOT_ANGLE_PROTOCOL_VERSION;
    uint32_t sync_request_sequence;
    uint32_t sync_chassis_tick;
    float rec_omega; // 底盘实际角速度，rad/s
};

static_assert(sizeof(float) == 4, "CAN angle protocol requires float32");
static_assert(std::is_trivially_copyable<Gimbal_Angle_Data_s>::value,
              "CAN angle data must be trivially copyable");
static_assert(sizeof(Gimbal_Angle_Data_s) == 8, "Yaw/pitch must fit one 8-byte CAN frame");
static_assert(offsetof(Gimbal_Angle_Data_s, yaw) == 0, "CAN yaw layout mismatch");
static_assert(offsetof(Gimbal_Angle_Data_s, pitch) == 4, "CAN pitch layout mismatch");
static_assert(sizeof(Chassis_Upload_Data_s) == 28,"CAN chassis payload must be 28 bytes");
static_assert(offsetof(Chassis_Upload_Data_s, sync_chassis_tick) == 20, "CAN chassis layout mismatch");
