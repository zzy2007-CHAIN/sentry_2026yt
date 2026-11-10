// /**
//  * @file robot_angle.h
//  * @brief 云台与底盘的双板通信封装，收发均使用 CanComm 分包和 CRC 校验。
//  * @details Dyaw::RunControl 调用 Update() 接收反馈，遥控命令每隔至少 5ms 发送。
//  *          云台 FDCAN1 连接底盘 FDCAN3：0x115 发命令，0x114 收反馈。
//  */
// #ifndef SENTRY_YT2026_ROBOT_ANGLE_H
// #define SENTRY_YT2026_ROBOT_ANGLE_H

// #include "INS_Task.h"
// #include "can_comm.h"
// #include "robot_angle_protocol.h"
// #include "robot_def.h"
//
// /**
//  * @brief 底盘命令发送单例，同时缓存底盘实际运动反馈。
//  * @note 首次调用 Instance() 会注册并启动 FDCAN1 通信，必须在外设和 DWT 初始化后。
//  *       Update() 与数据读取接口应在同一任务中使用；返回的引用指向模块内部缓存。
//  */
// class robot_angle
// {
// public:
//     /** @brief 发送速度、控制模式和编码器相对偏角，内部限制发送间隔至少 5ms。 */
//     void SendChassisCommand(const Chassis_Ctrl_Cmd_s& cmd);
//
//     /** @brief 获取底盘实际角速度 rad/s；反馈超过 100ms 无效时返回 0。 */
//     float GetChassisOmega() const
//     {
//         return IsChassisOnline() ? chassis_feedback_.rec_omega : 0.0f;
//     }
//     /** @brief 获取唯一实例，避免重复注册同一 CAN 接收 ID。 */
//     static robot_angle& Instance()
//     {
//         static robot_angle instance;
//         return instance;
//     }
//
//     /**
//      * @brief 取出并校验底盘反馈，由 Dyaw::RunControl 周期调用。
//      * @param attitude 为兼容原接口保留，当前不使用；IMU 角度直接用于本板云台闭环。
//      * @note 发送底盘命令由 SendChassisCommand() 单独完成。
//      */
//     void Update(const modules::InertialSystem::Attitude& attitude);
//
//     /** @brief 旧姿态缓存接口，当前控制链路不更新此缓存。 */
//     const Gimbal_Angle_Data_s& GetData() const { return angle_data_; }
//     /** @brief 获取最近一次底盘反馈；使用前应检查 IsChassisOnline()。 */
//     const Chassis_Upload_Data_s& GetChassisFeedback() const { return chassis_feedback_; }
//     /** @brief 至少收到过一包底盘反馈，且守护计数和 100ms 接收超时均有效。 */
//     bool IsChassisOnline() const;
//
//     static constexpr uint32_t Send_Period_Ms = 2U; ///< 旧姿态发送配置，当前未使用；底盘命令间隔由 SendChassisCommand 固定为 5ms。
//     static constexpr uint32_t Feedback_Timeout_Ms = 100U; ///< 底盘反馈有效时长，ms
//
//     // 禁止复制单例，防止通信实例的 owner_id 与对象生命周期不一致。
//     robot_angle(const robot_angle&) = delete;
//     robot_angle& operator=(const robot_angle&) = delete;
//
// private:
//     uint32_t last_command_tick_ = 0;
//     /** @brief 使用成员初始化列表注册 CanComm，与 chassis.cpp 的方式一致。 */
//     robot_angle();
//
//     Gimbal_Angle_Data_s angle_data_{};          ///< 旧姿态缓存，当前未更新。
//     Chassis_Upload_Data_s chassis_feedback_{}; ///< 最近一次完整底盘反馈，掉线后保留缓存
//     /// 0x115 发送 Chassis_Ctrl_Cmd_s；0x114 接收 Chassis_Upload_Data_s。
//     CanComm<Chassis_Ctrl_Cmd_s, Chassis_Upload_Data_s> can_comm;
//     uint32_t last_send_tick_ = 0U;             ///< 旧姿态发送计时，当前未使用。
//     uint32_t last_feedback_tick_ = 0U;         ///< 最近一次取出底盘新反馈的 HAL tick，ms
//     bool has_sent_ = false;                   ///< 旧姿态发送标志，当前未使用。
//     bool feedback_received_ = false;          ///< 曾收到反馈，避免启动时误判底盘在线
// };

// #endif // SENTRY_YT2026_ROBOT_ANGLE_H
