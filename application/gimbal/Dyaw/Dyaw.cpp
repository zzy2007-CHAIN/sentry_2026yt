/**
 * @file Dyaw.cpp
 * @brief DM4310 yaw 轴控制器实现
 */

#include "Dyaw.h"
#include "i6x_control.hpp"

// 由本板 INS_Task 发布的 BMI088 姿态，RunControl 中复制后用于角度闭环。
extern modules::InertialSystem::Attitude attitude;

extern "C" {
    volatile uint32_t robot_debug_flags = 0;
    volatile uint8_t robot_debug_wheel_mask = 0;
}

namespace
{
constexpr float TWO_PI = 2.0f * PI;
constexpr float RAD_TO_DEG = 180.0f / PI;
constexpr float Imu_Yaw_Direction = -1.0f;
}

void Dyaw::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DM4310MotorManager::Instance();

    // 初始化 yaw 轴 DM4310，CAN 端口及 ID 需要与实际接线和达妙上位机配置一致
    Motor::MotorInitConfig yaw_conf = {
        .motor_type = Motor::MotorType::DMJ4310,
        // .controller_setting = {
        //     .outer_loop_type = Motor::LoopType::OPEN_LOOP,             // 本板运行角度/速度双环 PID
        //     .close_loop_type_mask = static_cast<uint8_t>(Motor::LoopType::OPEN_LOOP),
        //     .feedforward_mask = Motor::FeedforwardType::NONE,
        //     .motor_reverse_flag = Motor::Direction::NORMAL,           // 方向统一由 Yaw_Direction 处理
        //     .feedback_reverse_flag = Motor::Direction::NORMAL,
        //     .angle_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
        //     .speed_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
        // },
        .controller_setting = {
            .outer_loop_type = Motor::LoopType::ANGLE_LOOP,             // 本板运行角度/速度双环 PID
            .close_loop_type_mask = static_cast<uint8_t>(Motor::LoopType::ANGLE_LOOP) |
             static_cast<uint8_t>(Motor::LoopType::SPEED_LOOP),
            .feedforward_mask = Motor::FeedforwardType::SPEED,
            .motor_reverse_flag = Motor::Direction::NORMAL,           // 方向统一由 Yaw_Direction 处理
            .feedback_reverse_flag = Motor::Direction::NORMAL,
            .angle_feedback_source = Motor::FeedbackSource::GYRO_FEED,
            .speed_feedback_source = Motor::FeedbackSource::GYRO_FEED,
        },


        // 本板角度环输出目标角速度，速度环输出目标力矩；电流环未启用
        .angle_pid_config = {
                                .kp = 8.5f,
                                .ki = 0.0f,
                                .kd = 0.0f,
                                .max_out = 70.0f,    //最大角速度输出/rad
                                .improve_flags = Control::PID::DerivativeFilter,
                                .deriv_lpf_rc = 0.005f,   // 5 ms
        },
        .speed_pid_config = {.kp = 3.63f,
                                .ki = 1.55f,
                                .kd = 0.0f,
                                .max_out = 25.0f,   // 力矩输出，N·m
                                .improve_flags = Control::PID::IntegralLimit
                                |Control::PID::ChangingIntRate,
                                .integral_limit = 10.0f,
                                .coef_a = 0.8f,
                                .coef_b = 0.2f,},
        .current_pid_config = {},

        .gyro_angle_feedback_ptr = &data.world_yaw,
        .gyro_speed_feedback_ptr = &data.world_yaw_speed,

        .can_config = {
            .can_handle = &hfdcan2, // 与双板通信共用 CAN1，按接收 ID 分发。
            // 电机 CAN ID=0x06；反馈 Master ID=0x06，须与驱动器配置一致。
            .tx_id = 0x01,
            .rx_id = 0x05,
            .callback = nullptr,
            .owner_id = nullptr,
        },
        .mit_mode_enabled = true,
        .dm_params = {
            .pos_set = 0.0f,
            .vel_set = 0.0f,
            .tor_set = 0.0f,
            .kp_set = DYaw_MIT_Kp,
            .kd_set = DYaw_MIT_Kd,
            .mode = Motor::DMControlMode::TORQUE_ONLY,
        },
    };

    yaw_conf.speed_feedforward_ptr = &chassis_speed_ff;

    motor = manager.Init(yaw_conf);
    if (motor == nullptr)
        return;

     // motor->SetControlMode(Motor::DMControlMode::POSITION_SPEED);
    motor->SetControlMode(Motor::DMControlMode::TORQUE_ONLY);
    motor->SetMITGains(DYaw_MIT_Kp, DYaw_MIT_Kd);
    motor->SetVelocityLimit(0.0f);
    motor->SetTorqueFeedforward(0.0f);

    initialized = true;
    YawEnabled = false; // 等通信任务提交有效遥控与姿态后才允许力矩输出。

    // 上电初始化只发送一次使能命令；有效遥控和 IMU 到来前发送零力矩。

    motor->SetEnable(true);
}

void Dyaw::SetImuYaw(float yaw_rad)
{
    data.world_yaw = Imu_Yaw_Direction * yaw_rad;
}

void Dyaw::InitRobotControl()
{
    if (robot_control_initialized)
        return;
    Init();
    robot_control_initialized = initialized;
}

// void Dyaw::UpdateRobotControl()
// {
//     if (!robot_control_initialized)
//         return;
//     // 在应用层补充解析 DBUS 第五通道（byte16/17），不改动 DR16 模块。
//     // 短暂屏蔽中断，使拨杆、摇杆、拨轮和帧计数来自同一次接收快照。
//     const uint32_t irq_state = __get_PRIMASK();
//     __disable_irq();
//     const uint32_t frame_count = dr16_frame_count;
//     if (frame_count != last_remote_frame_count)
//     {
//         remote_data = *DR16_GetData();
//         remote_yaw_wheel = (static_cast<uint16_t>(dr16_raw_data[16]) |
//                             (static_cast<uint16_t>(dr16_raw_data[17]) << 8)) & 0x07FFU;
//         last_remote_frame_count = frame_count;
//         last_remote_tick = HAL_GetTick();
//     }
//     __set_PRIMASK(irq_state);
//
//     const bool remote_online = frame_count != 0U &&
//                                (HAL_GetTick() - last_remote_tick) <= Remote_Lost_Timeout;
//     UpdateRemoteControl(
//     remote_data,
//     remote_online,
//     robot_angle::Instance().GetChassisOmega(),
//     Control_Period,
//     remote_yaw_wheel);
//
//     // 调试位：0 初始化、1 遥控在线、2 拨杆有效、3 非急停、
//     // 4 yaw 在线、5 yaw 已取零位、6 输出使能、7 四轮全部在线。
//     const bool switches_valid = IsValidRemoteSwitch(remote_data.rc.s1) &&
//                                 IsValidRemoteSwitch(remote_data.rc.s2);
//     const bool emergency_stop = remote_data.rc.s1 == RC_SW_DOWN &&
//                                 remote_data.rc.s2 == RC_SW_DOWN;
//     robot_debug_flags = 1U |
//                         (remote_online ? 1U << 1 : 0U) |
//                         (switches_valid ? 1U << 2 : 0U) |
//                         (!emergency_stop ? 1U << 3 : 0U) |
//                         (IsOnline() ? 1U << 4 : 0U) |
//                         (IsReady() ? 1U << 5 : 0U) |
//                         (IsEnabled() ? 1U << 6 : 0U) |
//                         (robot_debug_wheel_mask == 0x0FU ? 1U << 7 : 0U);
//
//     // 其余未使用字段置零；速度为云台坐标系下的 mm/s，由底盘板完成坐标变换。
//     Chassis_Ctrl_Cmd_s chassis_cmd{};
//     if (IsEnabled() && IsReady())
//     {
//         // 平移命令始终在云台坐标系下定义：x 向前，y 向左。
//         chassis_cmd.vx = static_cast<int16_t>(
//             -NormalizeRemoteChannel(remote_data.rc.ch3) * Max_Chassis_Speed);
//         chassis_cmd.vy = static_cast<int16_t>(
//             NormalizeRemoteChannel(remote_data.rc.ch2) * Max_Chassis_Speed);
//         // 分离模式由通道 0 控制小陀螺，不做偏角跟随；平移仍以云台为正前方。
//         const bool separated_mode = IsSeparatedMode(remote_data);
//         chassis_cmd.chassis_mode = separated_mode
//                                        ? CHASSIS_NO_FOLLOW
//                                        : CHASSIS_FOLLOW_GIMBAL_YAW;
//         // wz 协议单位为 0.01 rad/s，摇杆向右为顺时针（负 yaw）。
//         chassis_cmd.wz = separated_mode ? static_cast<int16_t>(
//             -NormalizeRemoteChannel(remote_data.rc.ch0) * Max_Chassis_Omega * 100.0f) : 0;
//         chassis_cmd.gimbal_mode = GIMBAL_GYRO_MODE;
//     }
//     else
//     {
//         chassis_cmd.chassis_mode = CHASSIS_ZERO_FORCE;
//         chassis_cmd.gimbal_mode = GIMBAL_ZERO_FORCE;
//     }
//
//     // 编码器相对软件零位的角度 rad -> 0.01°，不是 IMU 的世界 yaw。
//     // 上电取零位时，云台应朝向底盘正前方。
//     chassis_cmd.offset_angle = static_cast<int16_t>(
//     std::lround(GetRelativeAngle() * RAD_TO_DEG * 100.0f));
//
//     robot_angle::Instance().SendChassisCommand(chassis_cmd);
// }

void Dyaw::UpdateRobotControl()
{
    if (!robot_control_initialized)
        return;

    robot_comm::Instance().Update();
}

void Dyaw::Update()
{
    if (!initialized || motor == nullptr)
        return;

    // 更新反馈数据
    UpdateMeasure();

    // 检查电机状态并执行保护
    SafetyCheck();

    // 电机未就绪或被失能时，不更新控制目标
    if (!IsReady() || !YawEnabled)
        return;
    // 生成并写入本周期 MIT 控制目标
    YawMotionPlan();
}

// void Dyaw::UpdateRemoteControl(const RC_Ctl_t& remote,
//                                bool remote_online,
//                                float chassis_omega,
//                                float dt,
//                                uint16_t yaw_wheel)
// {
//     // DT7 两个拨杆同时向下为整车急停；失联或拨杆无效时禁止输出，保持电机使能。
//     const bool switches_valid = IsValidRemoteSwitch(remote.rc.s1) &&
//                                 IsValidRemoteSwitch(remote.rc.s2);
//     const bool emergency_stop = remote.rc.s1 == RC_SW_DOWN &&
//                                 remote.rc.s2 == RC_SW_DOWN;
//     const bool operator_enabled = remote_online && switches_valid && !emergency_stop;
//     SetEnable(operator_enabled);

//     UpdateMeasure();

//     chassis_speed_ff =
//     std::isfinite(chassis_omega) ? -chassis_omega : 0.0f;

//     // if (operator_enabled && std::isfinite(chassis_omega) &&
//     //     std::isfinite(dt) && dt > 0.0f)
//     if (operator_enabled &&
//     world_target_valid &&
//     std::isfinite(data.world_yaw) &&
//     std::isfinite(dt) && dt > 0.0f)
//     {
//         // 分离模式只使用左拨轮；拨轮越界时按中位处理，避免无效值驱动云台。
//         const uint16_t yaw_channel = IsSeparatedMode(remote)
//             ? ((yaw_wheel >= RC_CH_VALUE_MIN && yaw_wheel <= RC_CH_VALUE_MAX)
//                    ? yaw_wheel : RC_CH_VALUE_OFFSET)
//             : remote.rc.ch0;
//         // 沿用遥控器通道正向对应顺时针（负 yaw）的方向约定。
//         const float world_yaw_speed =
//             -NormalizeRemoteChannel(yaw_channel) * Max_Yaw_Speed;

//         // 下面注释行是旧的无 IMU 补偿方案；当前积分世界 yaw 目标，前馈在 Update 中计算。
//         // SetTargetSpeed(world_yaw_speed - chassis_omega, dt);
//         if (world_target_valid)
//             world_target_yaw =
//                 NormalizeAngle(world_target_yaw + world_yaw_speed * dt);
//     }'

// }

// void Dyaw::UpdateI6xRemote(
//     const FSi6XConfig::Output& rc,
//     bool run,
//     const modules::InertialSystem::Attitude& imu,
//     float dt)
// {
//     auto& state = I6xControl::GetState();
//
//     // 与旧工程一致：缓存最近一次有效姿态。
//     static float cached_yaw =
//         std::numeric_limits<float>::quiet_NaN();
//     static uint32_t cached_tick = 0U;
//
//     const uint32_t now = HAL_GetTick();
//
//     if (imu.valid && std::isfinite(imu.yaw_rad))
//     {
//         cached_yaw = imu.yaw_rad;
//         cached_tick = imu.sample_tick;
//     }
//
//     const bool imu_ok =
//         std::isfinite(cached_yaw) &&
//         now - cached_tick <= 100U;
//
//     SetImuYaw(
//         imu_ok
//             ? cached_yaw
//             : std::numeric_limits<float>::quiet_NaN());
//
//     SetEnable(run && imu_ok);
//
//     // 与旧工程一致：先更新反馈和目标初始化状态。
//     UpdateMeasure();
//
//     // 接收底盘实际角速度，恢复速度前馈。
//     auto& chassis = robot_angle_comm::Instance();
//     chassis.Update(imu);
//
//     const float chassis_omega = chassis.GetChassisOmega();
//     chassis_speed_ff =
//         std::isfinite(chassis_omega) ? -chassis_omega : 0.0f;
//
//     if (!run || !imu_ok ||
//         !world_target_valid ||
//         !std::isfinite(dt) || dt <= 0.0f)
//     {
//         state.dyaw_tracking = false;
//         return;
//     }
//
//     // 直接积分唯一的世界角度目标，摇杆回中时保持。
//     const float world_yaw_speed =
//         -I6xControl::Axis(rc.channel[FSi6XConfig::RIGHT_X]) *
//         I6xControl::kDyawSpeed;
//
//     world_target_yaw = NormalizeAngle(
//         world_target_yaw + world_yaw_speed * dt);
//
//     // 共用变量只同步记录结果，不再另行维护一个控制目标。
//     state.dyaw_target = world_target_yaw;
//     state.dyaw_tracking = true;
// }

void Dyaw::UpdateI6xRemote(
    const FSi6XConfig::Output& rc,
    bool run,
    const modules::InertialSystem::Attitude& imu,
    float dt)
{
    auto& state = I6xControl::GetState();
    // 每周期先清零，回中、急停或输入无效时不保留补偿。
    SetTorqueFeedforward(0.0f);

    // const bool imu_ok =
    //     imu.valid &&
    //     HAL_GetTick() - imu.sample_tick <= 20U &&
    //     std::isfinite(imu.yaw_rad);
    //
    // SetImuYaw(imu_ok
    //     ? imu.yaw_rad
    //     : std::numeric_limits<float>::quiet_NaN());

    // 缓存最近一次有效姿态，与旧工程采用相同的 100ms 超时。
    static float last_imu_yaw = 0.0f;
    static float last_imu_speed = 0.0f;
    static uint32_t last_imu_tick = 0U;
    static bool have_imu_sample = false;

    if (imu.valid &&
        std::isfinite(imu.yaw_rad) &&
        std::isfinite(imu.gyro_rad[2]))
    {
        last_imu_yaw = imu.yaw_rad;
        last_imu_speed = imu.gyro_rad[2];
        last_imu_tick = imu.sample_tick;
        have_imu_sample = true;
    }

    const bool imu_ok =
        have_imu_sample &&
        HAL_GetTick() - last_imu_tick <= 100U;

    SetImuYaw(imu_ok
        ? last_imu_yaw
        : std::numeric_limits<float>::quiet_NaN());

    // 与 world_yaw 保持相同的正负方向
    data.world_yaw_speed = imu_ok
        ? Imu_Yaw_Direction * last_imu_speed
        : 0.0f;

    SetEnable(run && imu_ok);
    // static float last_imu_yaw = 0.0f;
    // static uint32_t last_imu_tick = 0U;
    // static bool have_imu_sample = false;
    //
    // if (imu.valid && std::isfinite(imu.yaw_rad))
    // {
    //     last_imu_yaw = imu.yaw_rad;
    //     last_imu_tick = imu.sample_tick;  // 必须使用源采样时间
    //     have_imu_sample = true;
    // }
    //
    // const bool imu_ok =
    //     have_imu_sample &&
    //     HAL_GetTick() - last_imu_tick <= 100U;
    //
    // SetImuYaw(imu_ok
    //     ? last_imu_yaw
    //     : std::numeric_limits<float>::quiet_NaN());
    //
    // SetEnable(run && imu_ok);
    Update();

    if (!run || !imu_ok || !IsReady())
    {
        state.dyaw_tracking = false;
        return;
    }

    if (!state.dyaw_tracking)
        state.dyaw_target = GetData().world_yaw;

    state.dyaw_tracking = true;
    state.dyaw_target = std::remainder(
        state.dyaw_target
            + I6xControl::Axis(rc.channel[FSi6XConfig::RIGHT_X])
                * I6xControl::kDyawSpeed * dt,
        2.0f * PI);

    SetWorldTargetAngle(state.dyaw_target);

    constexpr float kFrictionTorque = 0.0f; // 摩擦补偿幅值

    // 与当前遥控目标积分方向一致；Axis()已经包含死区。
    const float move_command =
        I6xControl::Axis(rc.channel[FSi6XConfig::RIGHT_X]);

    if (move_command != 0.0f)
    {
        SetTorqueFeedforward(
            std::copysign(kFrictionTorque, move_command));
    }
}

void Dyaw::RunControl()
{
        if (!initialized || motor == nullptr)
            return;

        // 更新电机状态、输出许可及本周期控制目标。
        Update();

    // 只计算并发送当前 yaw 电机的力矩。
    motor->ControlTick();

    const float pid_torque = motor->GetTorqueCommand();
    float friction_torque = -DYaw_Direction * torque_feedforward;

    // PID正在制动或没有驱动力时，不叠加运动方向的补偿。
    if (friction_torque * pid_torque <= 0.0f)
        friction_torque = 0.0f;

    // 当前速度环max_out为5，补偿后的总输出也限制为±5。
    const float total_torque = Constrain(
        pid_torque + friction_torque, -25.0f, 25.0f);

    motor->SetTorqueFeedforward(total_torque - pid_torque);
    motor->Transmit();
}

void DyawControlTaskStep()
{
    auto& state = I6xControl::GetState();
    auto& yaw = Dyaw::Instance();
    if (!yaw.IsRobotControlInitialized())
        yaw.InitRobotControl();
    yaw.UpdateI6xRemote(state.rc, state.run, state.imu, state.dt);
    yaw.RunControl();
}

void Dyaw::UpdateMeasure()
{

    if (!std::isfinite(data.world_yaw) || !IsOnline())
    {
        world_target_valid = false;
    }

    if (!IsOnline())
        return;

    // 一次性复制反馈，避免回绕时位置与计圈值来自不同帧
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const Motor::DM4310Measure measure = motor->GetMeasure();
    __set_PRIMASK(irq_state);

    // 前提：已确认反馈实际按 ±12.5 rad 回绕
    constexpr float feedback_period = 25.0f;

    const float motor_total_angle =
        measure.position
        + static_cast<float>(measure.total_round) * feedback_period;
    // const Motor::DM4310Measure& measure = motor->GetMeasure();
    // const float motor_total_angle = GetMotorTotalAngle();

    // 首次收到有效反馈时，将当前云台方向设置为软件零位
    // if (!zero_position_valid)
    // {
    //     zero_motor_angle = measure.position;
    //     zero_motor_total_angle = motor_total_angle;
    //     target_angle = 0.0f;
    //     zero_position_valid = true;
    // }

    if (!zero_position_valid)
    {
        // 使用固定的机械正前方零位，不能取本次上电位置。
        zero_motor_angle = DYAW_ZERO_RAD;

        // 将连续角度基准放到与当前编码器位置最近的一圈。
        const float initial_offset =
            NormalizeAngle(measure.position - zero_motor_angle);

        zero_motor_total_angle =
            motor_total_angle - initial_offset;

        target_angle =
            NormalizeAngle(DYaw_Direction * initial_offset);

        zero_position_valid = true;
    }

    // data.relative_angle = NormalizeAngle(DYaw_Direction * (measure.position - zero_motor_angle));
    // data.total_angle = DYaw_Direction * (motor_total_angle - zero_motor_total_angle);
    // 先计算相对零位的连续角度
    data.total_angle =
        DYaw_Direction * (motor_total_angle - zero_motor_total_angle);
    // 再转换成底盘需要的 [-PI, PI) 差角
    data.relative_angle = NormalizeAngle(data.total_angle);
    data.real_speed = DYaw_Direction * measure.velocity;
    data.mos_temperature = measure.mos_temperature;
    data.rotor_temperature = measure.rotor_temperature;

    if (YawEnabled &&
    std::isfinite(data.world_yaw) &&
    !world_target_valid)
    {
        world_target_yaw = NormalizeAngle(data.world_yaw);
        motor->SetRef(data.world_yaw);  // 先准备好目标
        world_target_valid = true;
    }
}

void Dyaw::YawMotionPlan()
{
    // // 目标角度同时受机械限位和 MIT p_des 协议范围限制
    // target_angle = LimitTarget(target_angle);
    //
    // // 将云台逻辑角度转换回电机编码器方向
    // const float motor_target_angle = zero_motor_angle + Yaw_Direction * target_angle;

    // 使 PID 走最短角差，避免 +179° 到 -179° 被当成转 358°
    const float error = NormalizeAngle(world_target_yaw - data.world_yaw);

    motor->SetRef(data.world_yaw + error);
    motor->SetTorqueFeedforward(DYaw_Direction * torque_feedforward);

    // // MIT 模式：驱动器内部执行 Kp*(p_des-p) + Kd*(v_des-v) + t_ff
    // motor->SetPositionRef(motor_target_angle);
    // motor->SetVelocityLimit(DYaw_Direction * target_speed);
    // motor->SetMITGains(DYaw_MIT_Kp, DYaw_MIT_Kd);
    // motor->SetTorqueFeedforward(Yaw_Direction * torque_feedforward);
}

void Dyaw::SafetyCheck()
{
    // 电机保持上电使能；遥控停止、IMU 无效、离线或故障时仅禁止力矩输出。
    const bool output_allowed = YawEnabled && IsReady() &&
        GetMotorState() < 0x08U &&
        data.mos_temperature < DYaw_Mos_Max_Temperature &&
        data.rotor_temperature < DYaw_Rotor_Max_Temperature;
    motor->SetEnable(output_allowed);

    if (!output_allowed)
    {
        world_target_valid = false;
        chassis_speed_ff = 0.0f;
    }
}

void Dyaw::SetEnable(bool enable)
{
    // 这里只保存遥控器的输出许可，驱动器使能只在 Init() 中执行一次。
    YawEnabled = enable;
    if (!enable)
        world_target_valid = false;
}

void Dyaw::SetTargetAngle(float angle)
{
    if (std::isfinite(angle))
        target_angle = LimitTarget(angle);
}

void Dyaw::SetWorldTargetAngle(float angle)
{
    if (world_target_valid && std::isfinite(angle))
        world_target_yaw = NormalizeAngle(angle);
}

void Dyaw::AddTargetAngle(float delta_angle)
{
    if (std::isfinite(delta_angle))
        SetTargetAngle(target_angle + delta_angle);
}

void Dyaw::SetTargetSpeed(float speed, float dt)
{
    if (!std::isfinite(speed) || !std::isfinite(dt) || dt <= 0.0f)
        return;

    AddTargetAngle(speed * dt);
}

void Dyaw::SetMITTargetSpeed(float speed)
{
    if (std::isfinite(speed))
        target_speed = Constrain(speed, DYaw_MIT_Velocity_Min, DYaw_MIT_Velocity_Max);
}

void Dyaw::SetMITGains(float kp, float kd)
{
    if (!std::isfinite(kp) || !std::isfinite(kd))
        return;

    DYaw_MIT_Kp = Constrain(kp, 0.0f, 500.0f);
    DYaw_MIT_Kd = Constrain(kd, 0.0f, 5.0f);
}

void Dyaw::SetTorqueFeedforward(float torque)
{
    if (std::isfinite(torque))
        torque_feedforward = Constrain(torque, DYaw_MIT_Torque_Min, DYaw_MIT_Torque_Max);
}

void Dyaw::SetCurrentAsZero()
{
    if (!IsOnline())
        return;

    const Motor::DM4310Measure& measure = motor->GetMeasure();
    zero_motor_angle = measure.position;
    zero_motor_total_angle = GetMotorTotalAngle();

    data.relative_angle = 0.0f;
    data.total_angle = 0.0f;
    target_angle = 0.0f;
    zero_position_valid = true;
}

int16_t Dyaw::GetChassisOffsetAngle() const
{
    return static_cast<int16_t>(std::lround(data.relative_angle * RAD_TO_DEG));
}

bool Dyaw::IsOnline() const
{
    return initialized && motor != nullptr &&
           motor->GetOnlineStatus() == Motor::OnlineState::ONLINE;
}

uint8_t Dyaw::GetMotorState() const
{
    return motor == nullptr ? 0U : motor->GetErrorCode();
}

void Dyaw::GimbalToChassis(float gimbal_vx,
                           float gimbal_vy,
                           float& chassis_vx,
                           float& chassis_vy) const
{
    const float cos_yaw = std::cos(data.relative_angle);
    const float sin_yaw = std::sin(data.relative_angle);

    // v_chassis = R(yaw_offset) * v_gimbal
    chassis_vx = gimbal_vx * cos_yaw - gimbal_vy * sin_yaw;
    chassis_vy = gimbal_vx * sin_yaw + gimbal_vy * cos_yaw;
}

float Dyaw::LimitTarget(float angle) const
{
    float min_angle = DYaw_Min_Angle;
    float max_angle = DYaw_Max_Angle;

    if (zero_position_valid)
    {
        float protocol_min_angle;
        float protocol_max_angle;

        if (DYaw_Direction > 0.0f)
        {
            protocol_min_angle = DYaw_MIT_Position_Min - zero_motor_angle;
            protocol_max_angle = DYaw_MIT_Position_Max - zero_motor_angle;
        }
        else
        {
            protocol_min_angle = zero_motor_angle - DYaw_MIT_Position_Max;
            protocol_max_angle = zero_motor_angle - DYaw_MIT_Position_Min;
        }

        if (min_angle < protocol_min_angle)
            min_angle = protocol_min_angle;
        if (max_angle > protocol_max_angle)
            max_angle = protocol_max_angle;
    }

    return Constrain(angle, min_angle, max_angle);
}

float Dyaw::GetMotorTotalAngle() const
{
    if (motor == nullptr)
        return 0.0f;

    const Motor::DM4310Measure& measure = motor->GetMeasure();
    return measure.position + static_cast<float>(measure.total_round) * (DYaw_MIT_Position_Max - DYaw_MIT_Position_Min);
}

float Dyaw::NormalizeAngle(float angle)
{
    angle = std::fmod(angle + PI, TWO_PI);
    if (angle < 0.0f)
        angle += TWO_PI;

    return angle - PI;
}

float Dyaw::Constrain(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;

    return value;
}

// float Dyaw::NormalizeRemoteChannel(uint16_t raw)
// {
//     const int32_t value = static_cast<int32_t>(raw) - RC_CH_VALUE_OFFSET;
//     if (value >= -Remote_Deadband && value <= Remote_Deadband)
//         return 0.0f;

//     return Constrain(static_cast<float>(value) / Remote_Max_Value, -1.0f, 1.0f);
// }

// bool Dyaw::IsValidRemoteSwitch(uint8_t value)
// {
//     return value == RC_SW_UP || value == RC_SW_MID || value == RC_SW_DOWN;
// }

// bool Dyaw::IsSeparatedMode(const RC_Ctl_t& remote)
// {
//     return remote.rc.s1 == RC_SW_UP && remote.rc.s2 == RC_SW_UP;
// }
