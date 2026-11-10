// /**
//  * @file robot_angle.cpp
//  * @brief 云台 FDCAN1 双板通信：0x115 发底盘命令，0x114 收底盘反馈。
//  */
// #include "robot_angle.h"
// #include "fdcan.h"
// #include <cmath>
//
// // CanComm 构造时会注册接收回调、CAN 实例和离线守护实例
// // 两端 ID 交叉对应：本端 tx_id 等于对端 rx_id，本端 rx_id 等于对端 tx_id
// robot_angle::robot_angle()
//     : can_comm({
//           .can_config = {
//               .can_handle = &hfdcan1,
//               .tx_id = 0x115, // 云台 -> 底盘；与 chassis 的 rx_id 对应
//               .rx_id = 0x114, // 底盘 -> 云台；与 chassis 的 tx_id 对应
//           },
//           .daemon_reload = 10, // DaemonTask 每 10ms 检查一次，10 次为 100ms
//       })
// {
// }
//
// void robot_angle::SendChassisCommand(const Chassis_Ctrl_Cmd_s& cmd)
// {
//     // 控制任务每轮调用，实际命令发送间隔至少 5ms，避免占满总线。
//     const uint32_t now = HAL_GetTick();
//     if (now - last_command_tick_ < 5U)
//         return;
//
//     // CanComm 自动添加帧头、长度、CRC 和帧尾，再拆成最多 8 字节的 CAN 帧。
//     can_comm.Send(cmd);
//     last_command_tick_ = now;
// }
//
// void robot_angle::Update(
//     const modules::InertialSystem::Attitude&)
// {
//     // 本函数仅接收底盘反馈；保留姿态参数兼容原接口，不再发送裸 yaw/pitch。
//     Chassis_Upload_Data_s incoming{};
//
//     // 短暂关中断，避免 CAN 回调在复制反馈结构体时更新缓存。
//     const uint32_t irq = __get_PRIMASK();
//     __disable_irq();
//     const bool updated = can_comm.Get(incoming);
//     __set_PRIMASK(irq);
//
//     // 只有完整新包且协议版本一致时，才刷新反馈和接收时间。
//     if (updated &&
//         incoming.protocol_version == ROBOT_ANGLE_PROTOCOL_VERSION)
//     {
//         chassis_feedback_ = incoming;
//         last_feedback_tick_ = HAL_GetTick();
//         feedback_received_ = true;
//     }
// }
//
//
// bool robot_angle::IsChassisOnline() const
// {
//     // 首包标志排除启动误判；守护计数依赖 DaemonTask；时间差额外限制缓存年龄。
//     // 掉线只改变在线判断，GetChassisFeedback() 仍可返回最后一次缓存供调试。
//     return feedback_received_ && can_comm.IsOnline() &&
//            (HAL_GetTick() - last_feedback_tick_) <= Feedback_Timeout_Ms;
// }


// 以下为已停用的旧姿态发送方案；当前 0x115 仅用于 CanComm 底盘命令。
// void robot_angle::Update(const modules::InertialSystem::Attitude& attitude)
// {
//     // 1. 获取反向底盘反馈。Get() 只在收到并校验完整新包后返回 true。
//     // 接收回调在中断中写缓存，短临界区防止复制过程中数据被覆盖。
//     Chassis_Upload_Data_s incoming{};
//     const uint32_t primask = __get_PRIMASK();
//     __disable_irq();
//     const bool updated = can_comm.Get(incoming);
//     __set_PRIMASK(primask); // 恢复进入前的中断状态，兼容调用者原本已关闭中断的情况
//     const uint32_t now = HAL_GetTick();
//     if (updated && incoming.protocol_version == ROBOT_ANGLE_PROTOCOL_VERSION)
//     {
//         chassis_feedback_ = incoming;
//         last_feedback_tick_ = now;
//         feedback_received_ = true;
//     }
//
//     // 2. 只上传 yaw/pitch。源采样无效或已超时就不发送，避免把过期角度交给底盘做闭环；
//     //    底盘侧依靠 100ms 接收超时停用旧角度。
//     const bool valid = attitude.valid && std::isfinite(attitude.yaw_deg) &&
//         std::isfinite(attitude.pitch_deg) && now - attitude.sample_tick <= Feedback_Timeout_Ms;
//     if (!valid)
//         return;
//
//     angle_data_.yaw = attitude.yaw_deg;
//     angle_data_.pitch = attitude.pitch_deg;
//
//     // 3. 每隔至少 5ms 上传；无符号时间差允许 HAL tick 正常回绕，首包不等待完整周期。
//     if (has_sent_ && (now - last_send_tick_) < Send_Period_Ms)
//         return;
//
//     // 直接调用现有接口：yaw + pitch，共 8 字节、一个 CAN 帧。
//     canx_send_data(&hfdcan1, 0x115, reinterpret_cast<uint8_t*>(&angle_data_), sizeof(angle_data_));
//     last_send_tick_ = now; // 记录发送尝试时间
//     has_sent_ = true;
// }
