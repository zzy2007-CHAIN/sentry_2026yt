//
// Created by LENOVO on 2026/11/2.
//

#include "Xpicth.h"

/**
 * @brief 初始化 DM4340 pitch 电机
 */
void Xpicth::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DM4310MotorManager::Instance();

    Motor::MotorInitConfig xpitch_conf{};


    xpitch_conf.motor_type = Motor::MotorType::DMJ4310;

    xpitch_conf.controller_setting = {
        .outer_loop_type = Motor::LoopType::OPEN_LOOP,
        .close_loop_type_mask = 0,
        .feedforward_mask = Motor::FeedforwardType::NONE,
        .motor_reverse_flag = Motor::Direction::NORMAL,
        .feedback_reverse_flag = Motor::Direction::NORMAL,
        .angle_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
        .speed_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
    };

    xpitch_conf.angle_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = XPITCH_V_MAX,
    };

    xpitch_conf.speed_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = XPITCH_T_MAX,
    };

    xpitch_conf.current_pid_config = {};

    xpitch_conf.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan2,
        .tx_id = 0x04,
        .rx_id = 0x08,
        .callback = nullptr,
        .owner_id = nullptr,
    };

    xpitch_conf.mit_mode_enabled = true;

    xpitch_conf.dm_params = {
        .pos_set = 0.0f,
        .vel_set = 0.0f,
        .tor_set = 0.0f,
        .kp_set = XPITCH_MIT_Kp,
        .kd_set = XPITCH_MIT_Kd,
        .mode = Motor::DMControlMode::POSITION_SPEED,
    };

    motor = manager.Init(xpitch_conf);
    if (motor == nullptr)
        return;

    motor->SetControlMode(Motor::DMControlMode::POSITION_SPEED);
    motor->SetMITGains(XPITCH_MIT_Kp, XPITCH_MIT_Kd);
    motor->SetVelocityLimit(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetPositionRef(0.0f);

    initialized = true;
    pitch_enabled = false;
    enable_requested = false;
    target_valid = false;

    // 进入电机模式后关闭本地输出，等待上层使能。
    // 初始化时先发送 FD，让驱动器退出使能状态。
    // 这里的 Reset() 封装的是电机 FD 命令，不是复位 MCU，
    // 也不会设置编码器零点。
    motor->Reset();
    // 清除主控本地输出状态
    motor->SetEnable(false);
    // 发送零增益、零力矩 MIT 帧，覆盖可能残留的控制参数
    motor->ControlTick();
    motor->Transmit();
}

/**
 * @brief 初始化 pitch 控制
 */
void Xpicth::InitRobotControl()
{
    if (robot_control_initialized)
        return;

    Init();
    robot_control_initialized = initialized;
}

// /**
//  * @brief 更新外部陀螺仪 pitch
//  */
// void Xpicth::SetImuPitch(float pitch_rad,
//                             float speed_rad_s)
// {
//     if (!std::isfinite(pitch_rad) ||
//         !std::isfinite(speed_rad_s))
//     {
//         imu_pitch_valid = false;
//         imu_pitch_speed_valid = false;
//
//         data.Xpicth_relative_angle =
//             std::numeric_limits<float>::quiet_NaN();
//
//         data.Xpicth_real_speed =
//             std::numeric_limits<float>::quiet_NaN();
//
//         return;
//     }
//
//     imu_pitch = pitch_rad;
//     imu_pitch_speed = speed_rad_s;
//
//     data.Xpicth_imu_pitch =
//         XPITCH_Direction * pitch_rad;
//
//     data.Xpicth_imu_pitch_speed =
//         XPITCH_Direction * speed_rad_s;
//
//     data.Xpicth_real_speed =
//         data.Xpicth_imu_pitch_speed;
//
//     imu_pitch_valid = true;
//     imu_pitch_speed_valid = true;
//
//     if (zero_position_valid)
//     {
//         data.Xpicth_relative_angle =
//             XPITCH_Direction *
//             (imu_pitch - zero_imu_pitch);
//     }
// }

/**
 * @brief 固定周期控制入口
 */
void Xpicth::RunControl()
{
    if (!initialized || motor == nullptr)
        return;

    Update();

    // 角度环和速度环由 DM4340Motor::ControlTick() 在 MCU 侧执行。
    motor->ControlTick();
    motor->Transmit();
}

/**
 * @brief 更新反馈、保护和控制目标
 */
void Xpicth::Update()
{
    if (!initialized || motor == nullptr)
        return;

    UpdateMeasure();
    SafetyCheck();

    if (!pitch_enabled)
        return;

    PitchMotionPlan();
}

/**
 * @brief 更新编码器速度和电机温度
 */
void Xpicth::UpdateMeasure()
{
    if (!IsOnline())
    {
        pitch_enabled = false;
        enable_requested = false;
        target_valid = false;
        return;
    }

    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const Motor::DM4310Measure measure = motor->GetMeasure();
    __set_PRIMASK(irq_state);

    if (!std::isfinite(measure.position) ||
        !std::isfinite(measure.velocity) ||
        !std::isfinite(measure.mos_temperature) ||
        !std::isfinite(measure.rotor_temperature))
    {
        pitch_enabled = false;
        enable_requested = false;
        target_valid = false;
        return;
    }

    // data.Xpicth_real_speed = pitch_direction * measure.velocity;
    data.Xpicth_mos_temperature = measure.mos_temperature;
    data.Xpicth_rotor_temperature = measure.rotor_temperature;

    const float motor_total_angle =
    measure.position +
    static_cast<float>(measure.total_round) * XPITCH_FEEDBACK_PERIOD;

    data.Xpicth_motor_angle = measure.position;
    data.Xpicth_motor_total_angle = motor_total_angle;
    data.Xpicth_real_speed = XPITCH_Direction * measure.velocity;

    if (zero_position_valid)
    {
        data.Xpicth_relative_angle =
            XPITCH_Direction * (motor_total_angle - zero_motor_total_angle);
    }

    // if (!imu_pitch_valid)
    // {
    //     data.Xpicth_relative_angle =
    //         std::numeric_limits<float>::quiet_NaN();
    //     return;
    // }
    //
    // if (zero_position_valid)
    // {
    //     data.Xpicth_relative_angle =
    //         XPITCH_Direction * (imu_pitch - zero_imu_pitch);
    // }
}

/**
 * @brief 将限幅后的角度目标写入角度环
 */
void Xpicth::PitchMotionPlan()
{
        target_angle = LimitTarget(target_angle);

        const float motor_target =
            data.Xpicth_motor_angle +
            XPITCH_Direction * (target_angle - data.Xpicth_relative_angle);

        motor->SetMITGains(XPITCH_MIT_Kp, XPITCH_MIT_Kd);
        motor->SetVelocityLimit(0.0f);
        motor->SetTorqueFeedforward(0.0f);
        motor->SetPositionRef(motor_target);
    // target_angle = LimitTarget(target_angle);
    // motor->SetRef(target_angle);
}

/**
 * @brief 检查电机、陀螺仪和温度状态
 */
void Xpicth::SafetyCheck()
{
    pitch_enabled =
        enable_requested &&
        IsReady() &&
        GetMotorState() < 0x08U &&
        data.Xpicth_mos_temperature < XPITCH_Mos_Max_Temperature &&
        data.Xpicth_rotor_temperature < XPITCH_Rotor_Max_Temperature;

    if (!pitch_enabled)
    {
        target_valid = false;
        motor->SetTorqueFeedforward(0.0f);
        motor->SetEnable(false);
        return;
    }

    // 首次使能时以当前陀螺仪角度作为保持目标。
    if (!target_valid)
    {
        target_angle = LimitTarget(data.Xpicth_relative_angle);
        target_valid = true;
    }

    motor->SetEnable(true);
}

/**
 * @brief 设置 pitch 输出许可
 */
void Xpicth::SetEnable(bool enable)
{
    if (enable && !enable_requested)
        target_valid = false;

    enable_requested = enable;

    if (!enable)
    {
        pitch_enabled = false;
        target_valid = false;

        if (motor != nullptr)
        {
            motor->SetTorqueFeedforward(0.0f);
            motor->SetEnable(false);
        }
    }
}

/**
 * @brief 设置相对软件零位的目标角度
 */
void Xpicth::SetTargetAngle(float angle)
{
    if (!IsReady() || !std::isfinite(angle))
        return;

    target_angle = LimitTarget(angle);
    target_valid = true;
}

/**
 * @brief 将当前 IMU pitch 设为软件零位
 * @note 调用前应将机构放到定义的 pitch 零位，并关闭输出。
 */
bool Xpicth::SetCurrentAsZero()
{
    if (enable_requested || pitch_enabled || !IsOnline() ||
    !std::isfinite(data.Xpicth_motor_total_angle))
    {
        return false;
    }

    zero_motor_total_angle = data.Xpicth_motor_total_angle;
    zero_position_valid = true;
    data.Xpicth_relative_angle = 0.0f;
    target_angle = 0.0f;
    target_valid = false;

    motor->SetPositionRef(data.Xpicth_motor_angle);
    motor->SetVelocityLimit(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetEnable(false);
    return true;
    // if (enable_requested ||
    //     pitch_enabled ||
    //     !IsOnline() ||
    //     !imu_pitch_valid ||
    //     !imu_pitch_speed_valid)
    // {
    //     return false;
    // }
    //
    // zero_imu_pitch = imu_pitch;
    // zero_position_valid = true;
    //
    // data.Xpicth_relative_angle = 0.0f;
    // data.Xpicth_real_speed = data.Xpicth_imu_pitch_speed;
    //
    // target_angle = 0.0f;
    // target_valid = false;
    //
    // motor->SetRef(0.0f);
    // motor->SetTorqueFeedforward(0.0f);
    // motor->SetEnable(false);
    //
    // return true;
}

/**
 * @brief 判断电机是否在线
 */
bool Xpicth::IsOnline() const
{
    return initialized &&
           motor != nullptr &&
           motor->GetOnlineStatus() == Motor::OnlineState::ONLINE;
}

/**
 * @brief 判断 pitch 是否具备运行条件
 */
bool Xpicth::IsReady() const
{

    return initialized &&
           IsOnline() &&
           zero_position_valid &&
           std::isfinite(data.Xpicth_motor_angle) &&
           std::isfinite(data.Xpicth_motor_total_angle) &&
           std::isfinite(data.Xpicth_relative_angle) &&
           std::isfinite(data.Xpicth_real_speed) &&
           std::isfinite(data.Xpicth_mos_temperature) &&
           std::isfinite(data.Xpicth_rotor_temperature);
    // return initialized &&
    //        IsOnline() &&
    //        imu_pitch_valid &&
    //        imu_pitch_speed_valid &&
    //        zero_position_valid &&
    //        std::isfinite(data.Xpicth_relative_angle) &&
    //        std::isfinite(data.Xpicth_real_speed) &&
    //        std::isfinite(data.Xpicth_mos_temperature) &&
    //        std::isfinite(data.Xpicth_rotor_temperature);
}

/**
 * @brief 获取 DM4340 驱动器状态码
 */
uint8_t Xpicth::GetMotorState() const
{
    return motor == nullptr ? 0U : motor->GetErrorCode();
}

/**
 * @brief 限制目标角度到 0~90°
 */
float Xpicth::LimitTarget(float angle) const
{
    return Constrain(
        angle,
        XPITCH_MIN_ANGLE,
        XPITCH_MAX_ANGLE);
}

/**
 * @brief 数值限幅
 */
float Xpicth::Constrain(float value, float min, float max)
{
    if (value < min)
        return min;

    if (value > max)
        return max;

    return value;
}
