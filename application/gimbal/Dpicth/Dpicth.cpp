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

namespace
{
    constexpr float PITCH_P_MAX = 12.5f;
    constexpr float PITCH_V_MAX = 10.0f;
    constexpr float PITCH_T_MAX = 10.0f;

    /**
     * @brief 编码器反馈实际回绕周期
     * @details
     *  如果已经确认反馈以 2PI 回绕，则填写 2PI；
     *  如果 pitch 的 0~90°运动不会跨越反馈回绕点，
     *  或尚未确认回绕周期，则填写 0。
     */
    constexpr float PITCH_FEEDBACK_PERIOD = 0.0f;

    /**
     * @brief pitch 角度范围
     */
    constexpr float PITCH_MIN_ANGLE = 0.0f;
    constexpr float PITCH_MAX_ANGLE = 1.57079632679f;

    /**
     * @brief 角度环参数
     * @details 输出目标速度，单位 rad/s。
     */
    constexpr float PITCH_ANGLE_KP = 15.0f;

}

/**
 * @brief 初始化 DM4340 pitch 电机
 */
void Dpicth::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DM4340MotorManager::Instance();

    Motor::MotorInitConfig pitch_conf{};

    /*
     * 工程中的 MotorType 暂无 DM4340 枚举。
     * DM4340 实际由 DM4340MotorManager 管理，
     * 因此这里不使用 DMJ4310 枚举冒充 DM4340。
     */
    pitch_conf.motor_type = Motor::MotorType::NONE;

    /*
     * 角度环和速度环均使用编码器数据。
     *
     * data.relative_angle 和 data.real_speed
     * 都是由 DM4340 电机编码器计算得到的反馈值。
     */
    pitch_conf.controller_setting = {
        .outer_loop_type = Motor::LoopType::ANGLE_LOOP,

        .close_loop_type_mask =
            static_cast<uint8_t>(Motor::LoopType::ANGLE_LOOP) |
            static_cast<uint8_t>(Motor::LoopType::SPEED_LOOP),

        .feedforward_mask = Motor::FeedforwardType::NONE,

        .motor_reverse_flag = Motor::Direction::NORMAL,

        /*
         * relative_angle 和 real_speed 已经按照
         * pitch_direction 转换成机构正方向，
         * 所以最终力矩需要根据方向反向输出。
         */
        .feedback_reverse_flag =
            pitch_direction > 0.0f
                ? Motor::Direction::NORMAL
                : Motor::Direction::REVERSE,

        .angle_feedback_source = Motor::FeedbackSource::OTHER_FEED,
        .speed_feedback_source = Motor::FeedbackSource::OTHER_FEED,
    };

    /*
     * 角度环：
     * 目标角度 - 编码器反馈角度
     * 输出目标速度。
     */
    pitch_conf.angle_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = 0.0f, // 角速度输出，rad/s
    };

    /*
     * 速度环：
     * 目标速度 - 编码器反馈速度
     * 输出目标力矩。
     */
    pitch_conf.speed_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = 0.0f,
    };

    pitch_conf.current_pid_config = {};

    /*
     * 反馈数据由 UpdateMeasure() 更新，
     * 数据源本质上仍然是 DM4340 的电机编码器。
     */
    pitch_conf.other_angle_feedback_ptr =
        &data.relative_angle;

    pitch_conf.other_speed_feedback_ptr =
        &data.real_speed;

    pitch_conf.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan1,
        .tx_id = 0x07,
        .rx_id = 0x08,
        .callback = nullptr,
        .owner_id = nullptr,
    };

    pitch_conf.mit_mode_enabled = true;

    /*
     * 使用 MIT 力矩模式。
     * 角度环和速度环在 MCU 侧计算，
     * 最终通过 torque_command_ 发送力矩。
     */
    pitch_conf.dm_params = {
        .pos_set = 0.0f,
        .vel_set = 0.0f,
        .tor_set = 0.0f,
        .kp_set = 0.0f,
        .kd_set = 1.0f,
        .mode = Motor::DMControlMode::TORQUE_ONLY,
    };

    const Motor::DM4340Range pitch_range = {
        .p_max = PITCH_P_MAX,
        .v_max = PITCH_V_MAX,
        .t_max = PITCH_T_MAX,
        .feedback_period = PITCH_FEEDBACK_PERIOD,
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

    /*
     * 发送一次使能命令进入电机模式，
     * 随后立即关闭本地输出，等待上层 SetEnable(true)。
     */
    motor->SetEnable(true);
    motor->SetEnable(false);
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
            PITCH_FEEDBACK_PERIOD;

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

    motor->SetRef(target_angle);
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
        data.mos_temperature < Dpicth_mos_max_temperature &&
        data.rotor_temperature < Dpicth_rotor_max_temperature;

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

/**
 * @brief 将目标角度限制在 0~90°范围内
 */
float Dpicth::LimitTarget(float angle) const
{
    return Constrain(
        angle,
        PITCH_MIN_ANGLE,
        PITCH_MAX_ANGLE);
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
               PITCH_FEEDBACK_PERIOD;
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