#include "robot_comm.h"
#include "Dyaw.h"
#include "INS_Task.h"
#include "i6x_control.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

extern modules::InertialSystem::Attitude attitude;
extern "C" {
    extern volatile uint32_t robot_debug_flags;
}

#include "fdcan.h"
#include <cmath>

namespace
{
constexpr float RadToDeg = 57.2957795f;
}


// CanComm 构造时会注册接收回调、CAN 实例和离线守护实例
// 两端 ID 交叉对应：本端 tx_id 等于对端 rx_id，本端 rx_id 等于对端 tx_id
robot_angle_comm::robot_angle_comm()
    : can_comm({
          .can_config = {
              .can_handle = &hfdcan3,
              .tx_id = 0x115, // 云台 -> 底盘；与 chassis 的 rx_id 对应
              .rx_id = 0x114, // 底盘 -> 云台；与 chassis 的 tx_id 对应
          },
          .daemon_reload = 10, // DaemonTask 每 10ms 检查一次，10 次为 100ms
      })
{
}

void robot_angle_comm:: SendChassisCommand(const Chassis_Ctrl_Cmd_s& cmd)
{
    // 控制任务每轮调用，实际命令发送间隔至少 5ms，避免占满总线。
    const uint32_t now = HAL_GetTick();
    if (now - last_command_tick_ < 5U)
        return;

    // CanComm 自动添加帧头、长度、CRC 和帧尾，再拆成最多 8 字节的 CAN 帧。
    can_comm.Send(cmd);
    last_command_tick_ = now;
}

void robot_angle_comm::Update(
    const modules::InertialSystem::Attitude&)
{
    // 本函数仅接收底盘反馈；保留姿态参数兼容原接口，不再发送裸 yaw/pitch。
    Chassis_Upload_Data_s incoming{};

    // 短暂关中断，避免 CAN 回调在复制反馈结构体时更新缓存。
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const bool updated = can_comm.Get(incoming);
    __set_PRIMASK(irq);

    // 只有完整新包且协议版本一致时，才刷新反馈和接收时间。
    if (updated &&
        incoming.protocol_version == ROBOT_ANGLE_PROTOCOL_VERSION)
    {
        chassis_feedback_ = incoming;
        last_feedback_tick_ = HAL_GetTick();
        feedback_received_ = true;
    }
}


bool robot_angle_comm::IsChassisOnline() const
{
    // 首包标志排除启动误判；守护计数依赖 DaemonTask；时间差额外限制缓存年龄。
    // 掉线只改变在线判断，GetChassisFeedback() 仍可返回最后一次缓存供调试。
    return feedback_received_ && can_comm.IsOnline() &&
           (HAL_GetTick() - last_feedback_tick_) <= Feedback_Timeout_Ms;
}

void robot_comm::Update()
{
    auto& yaw = Dyaw::Instance();
    auto& link = robot_angle_comm::Instance();

    // 复制本板 IMU 快照。
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    const auto sample = attitude;
    __set_PRIMASK(irq);

    // 接收底盘实际速度、角速度反馈。
    link.Update(sample);

    const uint32_t now = HAL_GetTick(); // IMU 样本超时判断仍需要时间戳。
//     const float dt = last_update_tick_ == 0U
//         ? 0.001f
//         : static_cast<float>(now - last_update_tick_) * 0.001f;
//     last_update_tick_ = now;

    // 偶发缺少新样本时沿用最近有效姿态；源采样超过100ms才判无效。
    if (sample.valid && std::isfinite(sample.yaw_rad))
    {
        imu_yaw_ = sample.yaw_rad;
        last_imu_tick_ = sample.sample_tick;
    }
    yaw.SetImuYaw(now - last_imu_tick_ <= 100U
        ? imu_yaw_
        : std::numeric_limits<float>::quiet_NaN());

//     // 同步读取遥控器解包数据和第五通道。
//     irq = __get_PRIMASK();
//     __disable_irq();

//     const uint32_t frame_count = dr16_frame_count;
//     // 帧计数只统计有效帧；共享解析数据可能已被后续无效帧覆盖。
//     if (frame_count != last_frame_count_ && dr16_valid)
//     {
//         remote_ = *DR16_GetData();

//         yaw_wheel_ =
//             (static_cast<uint16_t>(dr16_raw_data[16]) |
//              (static_cast<uint16_t>(dr16_raw_data[17]) << 8))
//             & 0x07FFU;

//         last_frame_count_ = frame_count;
//         last_remote_tick_ = HAL_GetTick();
//     }

//     __set_PRIMASK(irq);

//     const bool remote_online =
//         frame_count != 0U &&
//         HAL_GetTick() - last_remote_tick_ <= 100U;

//     // Dyaw 保留遥控目标到 yaw 目标角度的转换。
//     // 此处只更新目标，不执行 PID 或发送电机控制帧。
//     yaw.UpdateRemoteControl(
//         remote_,
//         remote_online,
//         link.GetChassisOmega(),
//         dt,
//         yaw_wheel_);

//     // 保留原有调试状态位。
//     const bool switches_valid =
//         ValidSwitch(remote_.rc.s1) &&
//         ValidSwitch(remote_.rc.s2);

//     const bool emergency_stop =
//         remote_.rc.s1 == RC_SW_DOWN &&
//         remote_.rc.s2 == RC_SW_DOWN;

//     robot_debug_flags =
//         1U |
//         (remote_online ? 1U << 1 : 0U) |
//         (switches_valid ? 1U << 2 : 0U) |
//         (!emergency_stop ? 1U << 3 : 0U) |
//         (yaw.IsOnline() ? 1U << 4 : 0U) |
//         (yaw.IsReady() ? 1U << 5 : 0U) |
//         (yaw.IsEnabled() ? 1U << 6 : 0U) |
//         (0U);
    // DR16 已停用且尚无替代遥控器：维持 yaw 失能，不生成遥控目标。
    yaw.SetEnable(false);
    robot_debug_flags = 1U |
        (yaw.IsOnline() ? 1U << 4 : 0U) |
        (yaw.IsReady() ? 1U << 5 : 0U);

}

void robot_comm::Send()
{
    auto& yaw = Dyaw::Instance();
    Chassis_Ctrl_Cmd_s cmd{};

//     if (yaw.IsEnabled() && yaw.IsReady())
//     {
//         cmd.vx = static_cast<int16_t>(
//             -NormalizeChannel(remote_.rc.ch3) * MaxChassisSpeed);

//         cmd.vy = static_cast<int16_t>(
//             NormalizeChannel(remote_.rc.ch2) * MaxChassisSpeed);

//         const bool separated = SeparatedMode(remote_);

//         cmd.chassis_mode = separated
//             ? CHASSIS_NO_FOLLOW
//             : CHASSIS_FOLLOW_GIMBAL_YAW;

//         // 协议单位为 0.01 rad/s。
//         cmd.wz = separated
//             ? static_cast<int16_t>(
//                 -NormalizeChannel(remote_.rc.ch0) *
//                 MaxChassisOmega * 100.0f)
//             : 0;

//         cmd.gimbal_mode = GIMBAL_GYRO_MODE;
//     }
//     else
//     {
//         cmd.chassis_mode = CHASSIS_ZERO_FORCE;
//         cmd.gimbal_mode = GIMBAL_ZERO_FORCE;
//     }

    // 暂无遥控器接入，继续发送明确的零力命令，避免底盘沿用旧速度。
    cmd.chassis_mode = CHASSIS_ZERO_FORCE;
    cmd.gimbal_mode = GIMBAL_ZERO_FORCE;

    // 编码器相对偏角：rad -> 0.01°。
    cmd.offset_angle = static_cast<int16_t>(
        std::lround(yaw.GetRelativeAngle() * RadToDeg * 100.0f));

    // gimbal_chassis_debug.vx = cmd.vx;
    // gimbal_chassis_debug.vy = cmd.vy;
    // gimbal_chassis_debug.wz = cmd.wz;
    // gimbal_chassis_debug.offset_angle = cmd.offset_angle;
    // gimbal_chassis_debug.mode = cmd.chassis_mode;
    // gimbal_chassis_debug.yaw_enabled = yaw.IsEnabled();
    // gimbal_chassis_debug.yaw_ready = yaw.IsReady();

    robot_angle_comm::Instance().SendChassisCommand(cmd);
    // ++gimbal_chassis_debug.send_calls;
}

void ChassisI6xRemoteTaskStep()
{
    using namespace FSi6XConfig;

    const auto& state = I6xControl::GetState();
    const auto& sw = state.rc.switch_position;
    auto& yaw = Dyaw::Instance();
    auto& chassis = robot_angle_comm::Instance();

    Chassis_Ctrl_Cmd_s cmd{};
    cmd.loader_mode = LOAD_STOP;
    cmd.chassis_mode = CHASSIS_ZERO_FORCE;
    cmd.gimbal_mode = GIMBAL_ZERO_FORCE;

    const bool follow = sw[SWD] == SWITCH_HIGH;

    // 已由 Dyaw 归一化到 [-π, π)，单位 rad。
    const float relative_yaw = yaw.GetRelativeAngle();
    const bool angle_valid =
        yaw.IsOnline() && std::isfinite(relative_yaw);

    // 跟随时等待有效编码器差角。急停和遥控失联优先。
    if (state.run && (!follow || angle_valid))
    {
        cmd.chassis_mode =
            follow ? CHASSIS_FOLLOW_GIMBAL_YAW : CHASSIS_NO_FOLLOW;
        cmd.gimbal_mode =
            yaw.IsReady() ? GIMBAL_GYRO_MODE : GIMBAL_ZERO_FORCE;

        cmd.vx = static_cast<int16_t>(
            I6xControl::kForwardSign *
            I6xControl::Axis(state.rc.channel[LEFT_Y]) *
            I6xControl::kMoveSpeed);

        cmd.vy = static_cast<int16_t>(
            I6xControl::kLeftSign *
            I6xControl::Axis(state.rc.channel[LEFT_X]) *
            I6xControl::kMoveSpeed);

        if (std::isfinite(relative_yaw))
        {
            // 按板间协议打包为 0.01°。
            const long angle_cdeg =
                std::lround(relative_yaw * 18000.0f / PI);

            // 四舍五入可能得到 +18000，统一表示为 -18000。
            cmd.offset_angle = static_cast<int16_t>(
                angle_cdeg == 18000L ? -18000L : angle_cdeg);
        }

        // 跟随角速度由底盘板计算。独立模式下 A 控制小陀螺。
        if (!follow && sw[SWA] == SWITCH_HIGH)
        {
            cmd.wz =
                static_cast<int16_t>(I6xControl::kSpinSpeed * 100.0f);
        }
    }

    chassis.Update(state.imu);
    chassis.SendChassisCommand(cmd);
}

/*分离模式*/
// void ChassisI6xRemoteTaskStep()
// {
//     const auto& state = I6xControl::GetState();
//     auto& yaw = Dyaw::Instance();
//     auto& chassis = robot_angle_comm::Instance();
//     const auto& sw = state.rc.switch_position;
//
//     Chassis_Ctrl_Cmd_s cmd{};
//     cmd.loader_mode = LOAD_STOP;
//     cmd.chassis_mode = CHASSIS_ZERO_FORCE;
//     cmd.gimbal_mode = GIMBAL_ZERO_FORCE;
//
//     if (state.run)
//     {
//         cmd.chassis_mode = CHASSIS_NO_FOLLOW;
//         cmd.gimbal_mode =
//             yaw.IsReady() ? GIMBAL_GYRO_MODE : GIMBAL_ZERO_FORCE;
//
//         // 左摇杆始终控制底盘平移。
//         cmd.vx = static_cast<int16_t>(
//             I6xControl::kForwardSign *
//             I6xControl::Axis(state.rc.channel[FSi6XConfig::LEFT_Y]) *
//             I6xControl::kMoveSpeed);
//
//         cmd.vy = static_cast<int16_t>(
//             I6xControl::kLeftSign *
//             I6xControl::Axis(state.rc.channel[FSi6XConfig::LEFT_X]) *
//             I6xControl::kMoveSpeed);
//
//         // A 下拨时，在平移指令上叠加旋转速度。
//         cmd.wz =
//             sw[FSi6XConfig::SWA] == I6xControl::kDown
//                 ? static_cast<int16_t>(I6xControl::kSpinSpeed * 100.0f)
//                 : 0;
//
//         cmd.offset_angle = static_cast<int16_t>(
//             yaw.GetRelativeAngle() * 18000.0f / PI);
//     }
//
//     chassis.Update(state.imu);
//     chassis.SendChassisCommand(cmd);
// }



// /**
//  * @file robot_comm.cpp
//  * @brief FDCAN3 0x115 原始 8 字节 yaw/pitch 接收，0x114 反馈分包发送。
//  * @note 接收：裸帧，无非应用层封装，长度必须为 8。
//  *       发送：沿用 CanComm 的 's' + 长度 + 24B + CRC8 + 'e' 格式，共 28 字节分 4 帧。
//  */
// #include "robot_comm.h"
// #include "crc8.h"
// #include <cmath>
// #include <cstring>
//
// extern "C" {
// volatile RobotCommDebug robot_comm_debug{};
// }
//
// namespace {
// constexpr uint8_t kFrameHeader = 's';                     ///< 与 CanComm 的 FRAME_HEADER 一致
// constexpr uint8_t kFrameTail   = 'e';                     ///< 与 CanComm 的 FRAME_TAIL 一致
// constexpr uint8_t kTxFrameLen  = sizeof(Chassis_Upload_Data_s) + 4U; ///< 24 + 头/长/CRC/尾 = 28
// constexpr uint32_t kTxFrameCount = (kTxFrameLen + 7U) / 8U;          ///< 28 字节 -> 4 帧
//
// static_assert(sizeof(Gimbal_Angle_Data_s) == 8, "0x115 必须是单帧 8 字节裸格式");
// static_assert(kTxFrameLen <= 255U, "0x114 长度字段为 uint8");
// } // namespace
//
// void robot_comm::Init()
// {
//     if (initialized_) return;
//
//     bsp::FdcanConfig config{};
//     config.can_handle = &hfdcan3;
//     config.tx_id = 0x114;
//     config.rx_id = 0x115;
//     config.owner_id = this;
//     config.callback = &robot_comm::OnCanRx;
//
//     can_ins_ = bsp::FdcanManager::Instance().Register(config);
//     initialized_ = (can_ins_ != nullptr);
// }
//
// /*
//  * 中断上下文：只做长度校验、拷贝和打时间戳，不做浮点运算或调试字段刷新。
//  */
// void robot_comm::OnCanRx(bsp::FdcanInstance* ins)
// {
//     static_cast<robot_comm*>(ins->id)->HandleRx(ins);
// }
//
// void robot_comm::HandleRx(const bsp::FdcanInstance* ins)
// {
//     ++rx_frames_;
//     // README：底盘只接受长度为 8 的帧，其余直接丢弃。
//     if (ins->rx_len != sizeof(Gimbal_Angle_Data_s)) return;
//
//     std::memcpy(&rx_frame_, ins->rx_buff, sizeof(Gimbal_Angle_Data_s));
//     last_rx_tick_ = HAL_GetTick();
//     rx_pending_ = true;
// }
//
// void robot_comm::UpdateReceive()
// {
//     if (!initialized_) return;
//     robot_comm_debug.rx_frames = rx_frames_;
//     robot_comm_debug.tx_failed_frames = tx_failed_frames_;
//     robot_comm_debug.hal_error = hfdcan3.ErrorCode;
//
//     // 即使控制任务尚未看到断线，也应在恢复时作废跨越 100ms 间隔的参考。
//     // 用有符号差值：中断可能在本行之后才更新 received_tick，无符号减法会下溢误判。
//     const uint32_t now = HAL_GetTick();
//     if (gimbal_angle_received_ &&
//         static_cast<int32_t>(now - last_gimbal_angle_tick_) >
//             static_cast<int32_t>(Gimbal_Angle_Timeout_Ms)) {
//         InvalidateGimbalReference();
//     }
//
//     Gimbal_Angle_Data_s incoming{};
//     uint32_t received_tick = 0U;
//     const uint32_t primask = __get_PRIMASK();
//     __disable_irq();
//     const bool updated = rx_pending_;
//     if (updated) {
//         incoming = rx_frame_;
//         received_tick = last_rx_tick_;
//         rx_pending_ = false;
//     }
//     __set_PRIMASK(primask);
//     if (!updated) return;
//
//     ++robot_comm_debug.rx_packets;
//     robot_comm_debug.yaw_deg = incoming.yaw;
//     robot_comm_debug.pitch_deg = incoming.pitch;
//     if (!std::isfinite(incoming.yaw) || !std::isfinite(incoming.pitch)) {
//         robot_comm_debug.reject_reason = COMM_BAD_NUMBER;
//         InvalidateGimbalReference();
//         return;
//     }
//     // 帧可能在"取 now"之后、"进临界区"之前到达，此时 received_tick 比 now 大 1~2。
//     // 无符号减法会下溢成 ~0xFFFFFFFF 被误判过期，改用有符号差值，负数视为刚刚到达。
//     const int32_t age_ms = static_cast<int32_t>(now - received_tick);
//     if (age_ms > static_cast<int32_t>(Gimbal_Angle_Timeout_Ms)) {
//         robot_comm_debug.reject_reason = COMM_SOURCE_TOO_OLD;
//         return;
//     }
//
//     // 8 字节帧没有角速度或源时间戳；用本板接收时间估算 yaw 变化率，仅供静止判定。
//     float yaw_rate = std::numeric_limits<float>::quiet_NaN();
//     const uint32_t elapsed = received_tick - last_gimbal_angle_tick_;
//     if (gimbal_angle_received_ && elapsed > 0U && elapsed <= Gimbal_Angle_Timeout_Ms) {
//         const float rate = std::remainder(incoming.yaw - gimbal_angle_.yaw, 360.0f) *
//                            (1000.0f / static_cast<float>(elapsed));
//         if (std::isfinite(rate) && std::fabs(rate) <= 2000.0f) yaw_rate = rate;
//     }
//     yaw_rate_deg_ = yaw_rate;
//     robot_comm_debug.yaw_rate_deg_s = yaw_rate;
//     gimbal_angle_ = incoming;
//     last_gimbal_angle_tick_ = received_tick;
//     gimbal_angle_received_ = true;
//     ++robot_comm_debug.accepted_packets;
//     robot_comm_debug.reject_reason = COMM_ACCEPTED;
// }
//
// void robot_comm::InvalidateGimbalReference()
// {
//     if (gimbal_angle_received_) ++gimbal_reference_epoch_;
//     gimbal_angle_received_ = false;
//     yaw_rate_deg_ = std::numeric_limits<float>::quiet_NaN();
// }
//
// bool robot_comm::GetGimbalAngleAt(uint32_t chassis_tick, Gimbal_Angle_Data_s& angle) const
// {
//     if (!IsGimbalAngleOnline()) return false;
//     const int32_t elapsed = static_cast<int32_t>(chassis_tick - last_gimbal_angle_tick_);
//     if (elapsed < -static_cast<int32_t>(Gimbal_Angle_Timeout_Ms) ||
//         elapsed > static_cast<int32_t>(Gimbal_Angle_Timeout_Ms)) return false;
//     angle = gimbal_angle_; // 无源时间戳，不声称已对齐到 chassis_tick。
//     return true;
// }
//
// float robot_comm::GetGimbalYawRate() const
// {
//     return IsGimbalAngleOnline() ? yaw_rate_deg_ : std::numeric_limits<float>::quiet_NaN();
// }
//
// bool robot_comm::IsGimbalAngleOnline() const
// {
//     if (!initialized_ || !gimbal_angle_received_) return false;
//     // 统一用有符号差值：中断刚更新时 last_tick 可能比 now 大 1~2，无符号减法会下溢。
//     const int32_t age_ms = static_cast<int32_t>(HAL_GetTick() - last_gimbal_angle_tick_);
//     return age_ms >= -static_cast<int32_t>(Gimbal_Angle_Timeout_Ms) &&
//            age_ms <= static_cast<int32_t>(Gimbal_Angle_Timeout_Ms);
// }
//
// void robot_comm::SendChassisFeedback(const Chassis_Upload_Data_s& feedback)
// {
//     if (!initialized_) return;
//     chassis_feedback_ = feedback;
//     const uint32_t now = HAL_GetTick();
//     if (has_sent_ && now - last_send_tick_ < Send_Period_Ms) return;
//
//     chassis_feedback_.protocol_version = ROBOT_ANGLE_PROTOCOL_VERSION;
//     // 保留 0x114 原有内存布局；姿态通道不再使用对时请求。
//     chassis_feedback_.sync_request_sequence = 0U;
//     chassis_feedback_.sync_chassis_tick = 0U;
//
//     // 组帧格式与 CanComm 完全一致，云台侧仍按原状态机分包解析。
//     uint8_t frame[kTxFrameLen];
//     frame[0] = kFrameHeader;
//     frame[1] = static_cast<uint8_t>(sizeof(Chassis_Upload_Data_s));
//     std::memcpy(frame + 2, &chassis_feedback_, sizeof(Chassis_Upload_Data_s));
//     frame[2 + sizeof(Chassis_Upload_Data_s)] = crc_8(frame + 2, sizeof(Chassis_Upload_Data_s));
//     frame[kTxFrameLen - 1] = kFrameTail;
//
//     ++robot_comm_debug.tx_attempts;
//     for (uint32_t i = 0; i < kTxFrameCount; ++i) {
//         const uint8_t offset = static_cast<uint8_t>(i * 8U);
//         const uint8_t remain = static_cast<uint8_t>(kTxFrameLen - offset);
//         const uint8_t send_len = (remain >= 8U) ? 8U : remain;
//         can_ins_->SetDLC(send_len);
//         std::memcpy(can_ins_->tx_buff, frame + offset, send_len);
//         if (can_ins_->Transmit(100U) == 0U) ++tx_failed_frames_;
//     }
//     robot_comm_debug.tx_failed_frames = tx_failed_frames_;
//     last_send_tick_ = now;
//     has_sent_ = true;
// }
