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

    auto& manager = Motor::DM4340MotorManager::Instance();

    Motor::MotorInitConfig pitch_conf{};

    // 当前 MotorType 枚举没有 DM4340 项，实际由 DM4340MotorManager 注册。
    pitch_conf.motor_type = Motor::MotorType::NONE;

    pitch_conf.controller_setting = {
        .outer_loop_type = Motor::LoopType::ANGLE_LOOP,

        .close_loop_type_mask =
            static_cast<uint8_t>(Motor::LoopType::ANGLE_LOOP) |
            static_cast<uint8_t>(Motor::LoopType::SPEED_LOOP),

        .feedforward_mask = Motor::FeedforwardType::NONE,
        .motor_reverse_flag = Motor::Direction::NORMAL,

        // 反馈已转换到 pitch 机构正方向，输出力矩按方向转换。
        .feedback_reverse_flag =
            pitch_direction > 0.0f
                ? Motor::Direction::NORMAL
                : Motor::Direction::REVERSE,

        // 角度来自外部陀螺仪，速度来自电机编码器。
        .angle_feedback_source = Motor::FeedbackSource::GYRO_FEED,
        .speed_feedback_source = Motor::FeedbackSource::GYRO_FEED,
    };

    pitch_conf.angle_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = XPITCH_V_MAX,
    };

    pitch_conf.speed_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = XPITCH_T_MAX,
    };

    pitch_conf.current_pid_config = {};

    pitch_conf.gyro_angle_feedback_ptr =
        &data.Xpicth_relative_angle;

    pitch_conf.gyro_speed_feedback_ptr =
        &data.Xpicth_real_speed;

    pitch_conf.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan1,
        .tx_id = 0x07,
        .rx_id = 0x08,
        .callback = nullptr,
        .owner_id = nullptr,
    };

    pitch_conf.mit_mode_enabled = true;

    // MCU 执行角度环和速度环，MIT 报文发送计算所得力矩。
    pitch_conf.dm_params = {
        .pos_set = 0.0f,
        .vel_set = 0.0f,
        .tor_set = 0.0f,
        .kp_set = 0.0f,
        .kd_set = 0.0f,
        .mode = Motor::DMControlMode::TORQUE_ONLY,
    };

    const Motor::DM4340Range pitch_range = {
        .p_max = XPITCH_P_MAX,
        .v_max = XPITCH_V_MAX,
        .t_max = XPITCH_T_MAX,
        .feedback_period = XPITCH_FEEDBACK_PERIOD,
    };

    motor = manager.Init(pitch_conf, pitch_range);
    if (motor == nullptr)
        return;

    motor->SetControlMode(Motor::DMControlMode::TORQUE_ONLY);
    motor->SetMITGains(0.0f, 0.0f);
    motor->SetVelocityRef(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetRef(0.0f);

    initialized = true;
    pitch_enabled = false;
    enable_requested = false;
    target_valid = false;

    // 进入电机模式后关闭本地输出，等待上层使能。
    motor->SetEnable(true);
    motor->SetEnable(false);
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

/**
 * @brief 更新外部陀螺仪 pitch
 */
void Xpicth::SetImuPitch(float pitch_rad,
                            float speed_rad_s)
{
    if (!std::isfinite(pitch_rad) ||
        !std::isfinite(speed_rad_s))
    {
        imu_pitch_valid = false;
        imu_pitch_speed_valid = false;

        data.Xpicth_relative_angle =
            std::numeric_limits<float>::quiet_NaN();

        data.Xpicth_real_speed =
            std::numeric_limits<float>::quiet_NaN();

        return;
    }

    imu_pitch = pitch_rad;
    imu_pitch_speed = speed_rad_s;

    data.Xpicth_imu_pitch =
        pitch_direction * pitch_rad;

    data.Xpicth_imu_pitch_speed =
        pitch_direction * speed_rad_s;

    data.Xpicth_real_speed =
        data.Xpicth_imu_pitch_speed;

    imu_pitch_valid = true;
    imu_pitch_speed_valid = true;

    if (zero_position_valid)
    {
        data.Xpicth_relative_angle =
            pitch_direction *
            (imu_pitch - zero_imu_pitch);
    }
}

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
    const Motor::DM4340Measure measure = motor->GetMeasure();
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

    if (!imu_pitch_valid)
    {
        data.Xpicth_relative_angle =
            std::numeric_limits<float>::quiet_NaN();
        return;
    }

    if (zero_position_valid)
    {
        data.Xpicth_relative_angle =
            pitch_direction * (imu_pitch - zero_imu_pitch);
    }
}

/**
 * @brief 将限幅后的角度目标写入角度环
 */
void Xpicth::PitchMotionPlan()
{
    target_angle = LimitTarget(target_angle);
    motor->SetRef(target_angle);
}

/**
 * @brief 检查电机、陀螺仪和温度状态
 */
void Xpicth::SafetyCheck()
{
    pitch_enabled =
        enable_requested &&
        IsReady() &&
        GetMotorState() == 0U &&
        data.Xpicth_mos_temperature < Xpicth_mos_max_temperature &&
        data.Xpicth_rotor_temperature < Xpicth_rotor_max_temperature;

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
    if (enable_requested ||
        pitch_enabled ||
        !IsOnline() ||
        !imu_pitch_valid ||
        !imu_pitch_speed_valid)
    {
        return false;
    }

    zero_imu_pitch = imu_pitch;
    zero_position_valid = true;

    data.Xpicth_relative_angle = 0.0f;
    data.Xpicth_real_speed = data.Xpicth_imu_pitch_speed;

    target_angle = 0.0f;
    target_valid = false;

    motor->SetRef(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetEnable(false);

    return true;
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
           imu_pitch_valid &&
           imu_pitch_speed_valid &&
           zero_position_valid &&
           std::isfinite(data.Xpicth_relative_angle) &&
           std::isfinite(data.Xpicth_real_speed) &&
           std::isfinite(data.Xpicth_mos_temperature) &&
           std::isfinite(data.Xpicth_rotor_temperature);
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
