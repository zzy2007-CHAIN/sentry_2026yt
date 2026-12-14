#pragma once

#include <cstdint>
#include <limits>
#include "INS_Task.h"
#include "can_comm.h"
#include "robot_angle_protocol.h"
#include "robot_def.h"
#include "i6xconfig.hpp"

/**
 * @brief 底盘命令发送单例，同时缓存底盘实际运动反馈。
 * @note 首次调用 Instance() 会注册并启动 FDCAN1 通信，必须在外设和 DWT 初始化后。
 *       Update() 与数据读取接口应在同一任务中使用；返回的引用指向模块内部缓存。
 */
class robot_angle_comm
{
public:
    /** @brief 发送速度、控制模式和编码器相对偏角，内部限制发送间隔至少 5ms。 */
    void SendChassisCommand(const Chassis_Ctrl_Cmd_s& cmd);

    /** @brief 获取底盘实际角速度 rad/s；反馈超过 100ms 无效时返回 0。 */
    float GetChassisOmega() const
    {
        return IsChassisOnline() ? chassis_feedback_.rec_omega : 0.0f;
    }
    /** @brief 获取唯一实例，避免重复注册同一 CAN 接收 ID。 */
    static robot_angle_comm& Instance()
    {
        static robot_angle_comm instance;
        return instance;
    }

    /**
     * @brief 取出并校验底盘反馈，由 Dyaw::RunControl 周期调用。
     * @param attitude 为兼容原接口保留，当前不使用；IMU 角度直接用于本板云台闭环。
     * @note 发送底盘命令由 SendChassisCommand() 单独完成。
     */
    void Update(const modules::InertialSystem::Attitude& attitude);

    /** @brief 旧姿态缓存接口，当前控制链路不更新此缓存。 */
    const Gimbal_Angle_Data_s& GetData() const { return angle_data_; }
    /** @brief 获取最近一次底盘反馈；使用前应检查 IsChassisOnline()。 */
    const Chassis_Upload_Data_s& GetChassisFeedback() const { return chassis_feedback_; }
    /** @brief 至少收到过一包底盘反馈，且守护计数和 100ms 接收超时均有效。 */
    bool IsChassisOnline() const;

    static constexpr uint32_t Send_Period_Ms = 2U; ///< 旧姿态发送配置，当前未使用；底盘命令间隔由 SendChassisCommand 固定为 5ms。
    static constexpr uint32_t Feedback_Timeout_Ms = 100U; ///< `底盘反馈有效时长，ms

    // 禁止复制单例，防止通信实例的 owner_id 与对象生命周期不一致。
    robot_angle_comm(const robot_angle_comm&) = delete;
    robot_angle_comm& operator=(const robot_angle_comm&) = delete;

private:
    uint32_t last_command_tick_ = 0;
    /** @brief 使用成员初始化列表注册 CanComm，与 chassis.cpp 的方式一致。 */
    robot_angle_comm();

    Gimbal_Angle_Data_s angle_data_{};          ///< 旧姿态缓存，当前未更新。
    Chassis_Upload_Data_s chassis_feedback_{}; ///< 最近一次完整底盘反馈，掉线后保留缓存
    /// 0x115 发送 Chassis_Ctrl_Cmd_s；0x114 接收 Chassis_Upload_Data_s。
    CanComm<Chassis_Ctrl_Cmd_s, Chassis_Upload_Data_s> can_comm;
    uint32_t last_send_tick_ = 0U;             ///< 旧姿态发送计时，当前未使用。
    uint32_t last_feedback_tick_ = 0U;         ///< 最近一次取出底盘新反馈的 HAL tick，ms
    bool has_sent_ = false;                   ///< 旧姿态发送标志，当前未使用。
    bool feedback_received_ = false;          ///< 曾收到反馈，避免启动时误判底盘在线
};

using robot_angle = robot_angle_comm;

class robot_comm
{
public:
    static robot_comm& Instance()
    {
        static robot_comm instance;
        return instance;
    }

    // 更新本板姿态与底盘反馈；暂停遥控目标更新，维持 yaw 失能。
    void Update();

    // 组装底盘命令，由 robot_angle 限制发送频率。
    void Send();

private:
    robot_comm() = default;

//     RC_Ctl_t remote_{};
//     uint16_t yaw_wheel_ = RC_CH_VALUE_OFFSET;
//     uint32_t last_frame_count_ = 0;
//     uint32_t last_remote_tick_ = 0;
//     uint32_t last_update_tick_ = 0; // 遥控目标积分使用实际任务间隔。
    float imu_yaw_ = std::numeric_limits<float>::quiet_NaN();
    uint32_t last_imu_tick_ = 0; // 最近有效姿态的源采样时间。
};

void ChassisI6xRemoteTaskStep();


// /**
//  * @file robot_comm.h
//  * @brief 底盘侧 0x115 裸 8 字节 yaw/pitch 接收，0x114 底盘反馈发送。
//  * @note 不经 CanComm：接收方向直接注册 BSP FDCAN 回调（无帧头/长度/CRC/帧尾），
//  *       发送方向在内部按 CanComm 格式组帧，保证与云台侧分包解析兼容。
//  */
// #ifndef BASIC_FRAMEWORKSB_2026_ROBOT_COMM_H
// #define BASIC_FRAMEWORKSB_2026_ROBOT_COMM_H
// #include "bsp_can.h"
// #include "robot_angle_protocol.h"
// #include <limits>
//
// struct RobotCommDebug {
//     uint32_t rx_frames;          ///< 0x115 中断帧数，含长度不符被丢弃的帧
//     uint32_t rx_packets;         ///< 控制任务取出的 8 字节姿态帧数
//     uint32_t accepted_packets;   ///< 通过数值及接收超时检查的包数
//     uint32_t tx_attempts;        ///< SendChassisFeedback 实际组帧发送次数
//     uint32_t tx_failed_frames;   ///< 0x114 发送失败的 CAN 帧数
//     uint32_t hal_error;
//     uint32_t reject_reason;      ///< RobotCommRxResult
//     float yaw_deg;
//     float pitch_deg;
//     float yaw_rate_deg_s;        ///< 由本板接收时间与相邻 yaw 估算，不是上传字段
// };
//
// enum RobotCommRxResult : uint32_t {
//     COMM_WAIT_PACKET = 0,
//     COMM_BAD_NUMBER = 3,
//     COMM_SOURCE_TOO_OLD = 8, // 原始帧仅按本板接收时间判断超时
//     COMM_ACCEPTED = 10,
// };
// extern "C" volatile RobotCommDebug robot_comm_debug;
//
// class robot_comm
// {
// public:
//     static robot_comm& Instance()
//     {
//         static robot_comm instance;
//         return instance;
//     }
//     // 外设和 DWT 初始化后调用；重复调用不会重复注册。
//     void Init();
//     void UpdateReceive();
//     void SendChassisFeedback(const Chassis_Upload_Data_s& feedback);
//     const Gimbal_Angle_Data_s& GetGimbalAngle() const { return gimbal_angle_; }
//
//     // 兼容原接口：返回最近收到的姿态；检查时间窗口，不做跨板对时或角度外推。
//     bool GetGimbalAngleAt(uint32_t chassis_tick, Gimbal_Angle_Data_s& angle) const;
//     uint32_t GetGimbalReferenceEpoch() const { return gimbal_reference_epoch_; }
//     // 缺少相邻有效帧时为 NaN，防止把未知速度当成静止。
//     float GetGimbalYawRate() const;
//     bool IsGimbalAngleOnline() const;
//     const Chassis_Upload_Data_s& GetChassisFeedback() const { return chassis_feedback_; }
//     static constexpr uint32_t Send_Period_Ms = 5U;
//     static constexpr uint32_t Gimbal_Angle_Timeout_Ms = 100U;
//     robot_comm(const robot_comm&) = delete;
//     robot_comm& operator=(const robot_comm&) = delete;
//
// private:
//     robot_comm() = default;
//     void InvalidateGimbalReference();
//     // 以下两个函数在 FDCAN3 接收中断上下文中执行。
//     static void OnCanRx(bsp::FdcanInstance* ins);
//     void HandleRx(const bsp::FdcanInstance* ins);
//
//     bsp::FdcanInstance* can_ins_ = nullptr;
//     // rx_frame_/last_rx_tick_/rx_pending_ 由中断写、任务读，读写均需 __disable_irq 保护。
//     Gimbal_Angle_Data_s rx_frame_{};
//     volatile uint32_t last_rx_tick_ = 0U;
//     volatile bool rx_pending_ = false;
//     volatile uint32_t rx_frames_ = 0U;
//     Gimbal_Angle_Data_s gimbal_angle_{};
//     Chassis_Upload_Data_s chassis_feedback_{};
//     float yaw_rate_deg_ = std::numeric_limits<float>::quiet_NaN();
//     uint32_t gimbal_reference_epoch_ = 0U;
//     uint32_t last_gimbal_angle_tick_ = 0U; // 本板 CAN 中断接收时间
//     uint32_t last_send_tick_ = 0U;
//     uint32_t tx_failed_frames_ = 0U;
//     bool initialized_ = false;
//     bool gimbal_angle_received_ = false;
//     bool has_sent_ = false;
// };
// #endif
