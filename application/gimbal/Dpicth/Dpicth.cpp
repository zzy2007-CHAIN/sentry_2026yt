//
// Created by LENOVO on 2026/11/2.
//
#include "Dpicth.h"
#include "fdcan.h"
#include <cmath>
#include <limits>
/**
 * @file Dpicth.cpp
 * @brief DM4340 pitch 轴控制器实现
 * @details 使用电机编码器反馈，
 *          通过 MCU 角度环和速度环控制 pitch 轴。
 */



/**
 * @brief 初始化 DM4340 pitch 电机
 */
void Dpicth::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DM4340MotorManager::Instance();

    Motor::MotorInitConfig dpitch_conf{};

    /*
     * 工程中的 MotorType 暂无 DM4340 枚举。
     * DM4340 实际由 DM4340MotorManager 管理，
     * 因此这里不使用 DMJ4310 枚举冒充 DM4340。
     */
    dpitch_conf.motor_type = Motor::MotorType::DM4340;

    /*
     * 角度环和速度环均使用编码器数据。
     *
     * data.relative_angle 和 data.real_speed
     * 都是由 DM4340 电机编码器计算得到的反馈值。
     */
    dpitch_conf.controller_setting = {
        .outer_loop_type = Motor::LoopType::OPEN_LOOP,
        .close_loop_type_mask = 0,
        .feedforward_mask = Motor::FeedforwardType::NONE,
        .motor_reverse_flag = Motor::Direction::NORMAL,
        .feedback_reverse_flag = Motor::Direction::NORMAL,
        .angle_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
        .speed_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
    };

    dpitch_conf.angle_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = 0.0f, // 角速度输出，rad/s
    };
    dpitch_conf.speed_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = 0.0f,
    };

    dpitch_conf.current_pid_config = {};

    /*
     * 反馈数据由 UpdateMeasure() 更新，
     * 数据源本质上仍然是 DM4340 的电机编码器。
     */
    dpitch_conf.other_angle_feedback_ptr =
        &data.relative_angle;

    dpitch_conf.other_speed_feedback_ptr =
        &data.real_speed;

    dpitch_conf.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan2,
        .tx_id = 0x03,
        .rx_id = 0x07,
        .callback = nullptr,
        .owner_id = nullptr,
    };

    dpitch_conf.mit_mode_enabled = true;

    /*
     * 使用 MIT 力矩模式。
     * 角度环和速度环在 MCU 侧计算，
     * 最终通过 torque_command_ 发送力矩。
     */
    dpitch_conf.dm_params = {
        .pos_set = 0.0f,
        .vel_set = 0.0f,
        .tor_set = 0.0f,
        .kp_set = DPITCH_MIT_Kp,
        .kd_set = DPITCH_MIT_Kd,
        .mode = Motor::DMControlMode::POSITION_SPEED,
    };

    const Motor::DM4340Range dpitch_range = {
        .p_max = DPITCH_P_MAX,
        .v_max = DPITCH_V_MAX,
        .t_max = DPITCH_T_MAX,
        .feedback_period = DPITCH_FEEDBACK_PERIOD,
    };

    motor = manager.Init(dpitch_conf, dpitch_range);

    if (motor == nullptr)
        return;

    motor->SetControlMode(Motor::DMControlMode::POSITION_SPEED);
    motor->SetMITGains(DPITCH_MIT_Kp, DPITCH_MIT_Kd);
    motor->SetVelocityRef(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetPositionRef(0.0f);

    initialized = true;
    pitch_enabled = false;
    enable_requested = false;
    target_valid = false;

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
void Dpicth::InitRobotControl()
{
    if (robot_control_initialized)
        return;

    Init();

    robot_control_initialized = initialized;
}

/**
 * @brief 固定周期控制入口
 */
void Dpicth::RunControl()
{
    if (!initialized || motor == nullptr)
        return;

    Update();

    /*
     * DM4340 内部负责将角度环、速度环结果
     * 计算成 MIT 力矩输出。
     */
    motor->ControlTick();
    motor->Transmit();
}

/**
 * @brief 更新反馈和控制状态
 */
void Dpicth::Update()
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
 * @brief 更新编码器反馈
 */
void Dpicth::UpdateMeasure()
{
    if (!IsOnline())
    {
        /*
         * 掉线期间可能发生机械运动，
         * 恢复通信后必须重新确认软件零位。
         */
        zero_position_valid = false;
        target_valid = false;
        pitch_enabled = false;
        enable_requested = false;
        return;
    }

    /*
     * 一次性复制完整反馈，避免多个字段来自不同接收帧。
     */
    const uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    const Motor::DM4340Measure measure = motor->GetMeasure();
    __set_PRIMASK(irq_state);

    if (!std::isfinite(measure.position) ||
        !std::isfinite(measure.velocity) ||
        !std::isfinite(measure.mos_temperature) ||
        !std::isfinite(measure.rotor_temperature))
    {
        zero_position_valid = false;
        target_valid = false;
        pitch_enabled = false;
        enable_requested = false;
        return;
    }

    const float motor_total_angle =
        measure.position +
        static_cast<float>(measure.total_round) *
            DPITCH_FEEDBACK_PERIOD;

    data.motor_angle = measure.position;

    /*
     * 将编码器正方向转换成 pitch 机构正方向。
     */
    data.real_speed =
        pitch_direction * measure.velocity;

    data.mos_temperature = measure.mos_temperature;
    data.rotor_temperature = measure.rotor_temperature;

    if (zero_position_valid)
    {
        data.relative_angle =
            pitch_direction *
            (motor_total_angle - zero_motor_total_angle);
    }
}

/**
 * @brief 生成本周期角度环目标
 */
void Dpicth::PitchMotionPlan()
{
    /*
     * 角度目标使用相对软件零位坐标，
     * 与 other_angle_feedback_ptr 指向的反馈坐标一致。
     */
    target_angle = LimitTarget(target_angle);

    const float motor_target =
    data.motor_angle +
    pitch_direction * (target_angle - data.relative_angle);

    motor->SetVelocityRef(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetPositionRef(motor_target);
}

/**
 * @brief 执行保护检查
 */
void Dpicth::SafetyCheck()
{
    const bool output_allowed =
        enable_requested &&
        IsReady() &&
        GetMotorState() == 0U &&
        data.mos_temperature < DPITCH_Mos_Max_Temperature &&
        data.rotor_temperature < DPITCH_Rotor_Max_Temperature;

    pitch_enabled = output_allowed;

    if (!pitch_enabled)
    {
        target_valid = false;

        motor->SetTorqueFeedforward(0.0f);
        motor->SetEnable(false);
        return;
    }

    /*
     * 第一次使能时，将当前位置作为保持目标，
     * 避免电机突然追赶旧目标。
     */
    if (!target_valid)
    {
        target_angle = LimitTarget(data.relative_angle);
        target_valid = true;
    }

    motor->SetEnable(true);
}

/**
 * @brief 设置 pitch 输出许可
 */
void Dpicth::SetEnable(bool enable)
{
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
 * @brief 设置目标角度
 */
void Dpicth::SetTargetAngle(float angle)
{
    if (!IsReady() ||
        !std::isfinite(angle))
    {
        return;
    }

    target_angle = LimitTarget(angle);
    target_valid = true;
}

/**
 * @brief 将当前位置设为软件零位
 */
bool Dpicth::SetCurrentAsZero()
{
    /*
     * 标定时必须关闭输出，
     * 并且电机已经收到有效编码器反馈。
     */
    if (enable_requested ||
        pitch_enabled ||
        !IsOnline())
    {
        return false;
    }

    const float motor_total_angle =
        GetMotorTotalAngle();

    if (!std::isfinite(motor_total_angle))
        return false;

    zero_motor_total_angle = motor_total_angle;
    zero_position_valid = true;

    data.relative_angle = 0.0f;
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
bool Dpicth::IsOnline() const
{
    return initialized &&
           motor != nullptr &&
           motor->GetOnlineStatus() == Motor::OnlineState::ONLINE;
}

/**
 * @brief 判断 pitch 是否已经具备运行条件
 */
bool Dpicth::IsReady() const
{
    return initialized &&
           IsOnline() &&
           zero_position_valid &&
           std::isfinite(data.relative_angle) &&
           std::isfinite(data.real_speed) &&
           std::isfinite(data.mos_temperature) &&
           std::isfinite(data.rotor_temperature);
}

/**
 * @brief 获取 DM4340 驱动器状态码
 */
uint8_t Dpicth::GetMotorState() const
{
    return motor == nullptr
        ? 0U
        : motor->GetErrorCode();
}

uint8_t Dpicth::GetDriverState() const
{
    return motor == nullptr
        ? 0xFFU
        : motor->GetDriverState();
}

/**
 * @brief 将目标角度限制在 0~90°范围内
 */
float Dpicth::LimitTarget(float angle) const
{
    return Constrain(
        angle,
        DPITCH_MIN_ANGLE,
        DPITCH_MAX_ANGLE);
}

/**
 * @brief 获取编码器连续角度
 */
float Dpicth::GetMotorTotalAngle() const
{
    if (!IsOnline())
        return std::numeric_limits<float>::quiet_NaN();

    const uint32_t irq_state = __get_PRIMASK();

    __disable_irq();
    const Motor::DM4340Measure measure = motor->GetMeasure();
    __set_PRIMASK(irq_state);

    if (!std::isfinite(measure.position) ||
        !std::isfinite(measure.total_round))
    {
        return std::numeric_limits<float>::quiet_NaN();
    }

    return measure.position +
           static_cast<float>(measure.total_round) *
               DPITCH_FEEDBACK_PERIOD;
}

/**
 * @brief 数值限幅
 */
float Dpicth::Constrain(float value,
                        float min,
                        float max)
{
    if (value < min)
        return min;

    if (value > max)
        return max;

    return value;
}
