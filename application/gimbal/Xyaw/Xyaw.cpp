#include "Xyaw.h"
#include "i6x_control.hpp"

extern "C" {
    volatile float xyaw_motor_angle_debug = 0.0f;    // 原始单圈编码器角度，rad
    volatile float xyaw_relative_angle_debug = 0.0f; // 相对机械零位的连续角度，rad
}

namespace
{
    constexpr float XYAW_CONTROL_PERIOD = 0.001f;       // 控制周期，秒
    constexpr float XYAW_SPEED_FF_GAIN = 0.2f;          // 前馈放大系数，调试起点
    constexpr float XYAW_MAX_SPEED_FEEDFORWARD = 5.0f;   // 前馈限幅，rad/s
}

Xyaw& Xyaw::Instance()
{
    static Xyaw instance;
    return instance;
}

void Xyaw::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DM4310MotorManager::Instance();
    Motor::MotorInitConfig xyaw_conf{};

    xyaw_conf.motor_type = Motor::MotorType::DMJ4310;

    xyaw_conf.controller_setting = {
        .outer_loop_type = Motor::LoopType::OPEN_LOOP,
        .close_loop_type_mask = 0,
        .feedforward_mask = Motor::FeedforwardType::NONE,
        .motor_reverse_flag = Motor::Direction::NORMAL,
        .feedback_reverse_flag = Motor::Direction::NORMAL,
        .angle_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
        .speed_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
    };

    // 角度环：输出目标速度。运行时不支持修改 max_out，
    // 因此增益全部置 0，仅保留结构，速度限幅由本类自己完成。
    xyaw_conf.angle_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = 0,
    };

    // 速度环：输出目标力矩，量程即 MIT 协议力矩上限。
    xyaw_conf.speed_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = 0,
    };

    xyaw_conf.current_pid_config = {};

    // // 反馈源指向本类缓存的相对角度与实际速度，
    // // 两者已在 UpdateMeasure() 中做过方向归一。
    // yaw_conf.other_angle_feedback_ptr = &data.relative_angle;
    // yaw_conf.other_speed_feedback_ptr = &data.real_speed;
    // // 将计算出的角速度前馈接入 MCU 双环控制。
    // yaw_conf.speed_feedforward_ptr = &Xyaw_target_speed_feedforward;

    xyaw_conf.can_config = {
        .can_handle = &hfdcan2,   // 按实际接线修改
        .tx_id = 0x02,        // 按实际接线修改
        .rx_id = 0x06,        // 按实际接线修改
        .callback = nullptr,
        .owner_id = nullptr,
    };

    xyaw_conf.mit_mode_enabled = true;

    xyaw_conf.dm_params = {
        .pos_set = 0.0f,
        .vel_set = 0.0f,
        .tor_set = 0.0f,
        .kp_set = XYaw_MIT_Kp,
        .kd_set = XYaw_MIT_Kd,
        .mode = Motor::DMControlMode::POSITION_SPEED,

    };

    motor = manager.Init(xyaw_conf);
    if (motor == nullptr)
        return;

    // 力矩模式下 Kp/Kd/速度上限均置 0，控制量只来自力矩前馈。
    motor->SetControlMode(Motor::DMControlMode::POSITION_SPEED);
    motor->SetMITGains(XYaw_MIT_Kp, XYaw_MIT_Kd);
    motor->SetVelocityLimit(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetRef(0.0f);

    initialized = true;
    enable_requested = false;
    output_allowed = false;
    target_valid = false;

    // Xyaw 内部默认机械限位
    min_angle = XYAW_MIN_ANGLE;
    max_angle = XYAW_MAX_ANGLE;
    limit_margin = XYAW_LIMIT_MARGIN;
    limits_configured = true;
    // Xyaw 内部默认目标速度上限
    max_speed = XYAW_DEFAULT_MAX_SPEED;

    limit_state = Xyaw_4310::LimitState::NONE;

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

float Xyaw::UpdateI6xRemote(float vrb, bool run, float dt)
{
    auto& state = I6xControl::GetState();

    if (!run)
    {
        state.vrb_home = false;
        state.vrb_active = false;
        state.previous_vrb = vrb;
        return 0.0f;
    }

    if (vrb < -0.9f)
    {
        state.vrb_home = true;
        state.vrb_active = false;
    }
    else if (state.vrb_home && !state.vrb_active &&
             (std::fabs(vrb) < 0.08f ||
              (state.previous_vrb < 0.0f && vrb >= 0.0f)))
    {
        state.vrb_active = true;
    }

    state.previous_vrb = vrb;

    const float speed =
        state.vrb_active && std::fabs(vrb) > 0.08f
            ? I6xControl::kXyawSign * vrb * I6xControl::kXyawSpeed
            : 0.0f;

    return speed * dt;
}


/**
 * @brief 固定周期调用入口
 * @details 在 RTOS 任务中按固定周期调用（建议 1 kHz）：
 *          先刷新状态与目标，再执行一次驱动器控制计算与 MIT 报文发送。
 * @note 未初始化或电机指针为空时直接返回，避免空指针访问。
 */
void Xyaw::RunControl()
{
    if (!initialized || motor == nullptr)
        return;

    Update();

    // 停止状态下，驱动器会清零控制输出。
    motor->ControlTick();
    motor->Transmit();
}

/**
 * @brief 更新反馈、保护和控制目标
 * @details 顺序不能随意调整：
 *          1. UpdateMeasure()   刷新编码器角度、速度、温度；
 *          2. UpdateLimitState() 依据新角度更新限位状态；
 *          3. SafetyCheck()     决定本周期是否允许输出；
 *          4. YawMotionPlan()   仅在允许输出时生成控制量。
 */
void Xyaw::Update()
{
    if (!initialized || motor == nullptr)
        return;

    XYaw_UpdateMeasure();
    UpdateLimitState();
    XYaw_SafetyCheck();

    if (!output_allowed)
        return;

    XYawMotionPlan();
}

/**
 * @brief 更新电机编码器反馈
 * @details 从驱动器中取出最近一帧反馈，换算为：
 *          - data.motor_angle    单圈原始位置；
 *          - data.relative_angle 相对软件零位的连续角度（带方向归一）；
 *          - data.real_speed     机构正方向下的实际角速度；
 *          - 两路温度。
 * @note 离线、反馈含非法值时，主动作废零位与目标，
 *       要求恢复后重新确认机械零位，避免用错误基准继续控制。
 */
void Xyaw::XYaw_UpdateMeasure()
{
    if (!IsOnline())
    {
        // 离线期间可能发生运动或驱动器重启，
        // 本参考实现要求恢复后重新确认机械零位。
        zero_position_valid = false;
        target_valid = false;
        return;
    }

    // 在短临界区中复制一次反馈，避免字段来自不同帧。
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const Motor::DM4310Measure measure = motor->GetMeasure();
    __set_PRIMASK(irq_state);

    // 任意字段非法都视为本帧无效，防止 NaN/Inf 污染控制量。
    if (!std::isfinite(measure.position) ||
        !std::isfinite(measure.velocity) ||
        !std::isfinite(measure.mos_temperature) ||
        !std::isfinite(measure.rotor_temperature))
    {
        zero_position_valid = false;
        target_valid = false;
        return;
    }

    // 单圈位置 + 圈数 × 单圈跨度 = 连续多圈角度。
    const float motor_total_angle =
        measure.position +
        static_cast<float>(measure.total_round) *
            (XYaw_MIT_Position_Max - XYaw_MIT_Position_Min);

    data.motor_angle = measure.position;
    xyaw_motor_angle_debug = measure.position;
    data.real_speed = Xyaw_direction * measure.velocity;
    data.mos_temperature = measure.mos_temperature;
    data.rotor_temperature = measure.rotor_temperature;

    // 零位未标定时不更新相对角度，保持上层读到的角度为最近一次有效值。
    if (zero_position_valid)
    {
        data.relative_angle =
            Xyaw_direction *
            (motor_total_angle - zero_motor_total_angle);
    }
    xyaw_relative_angle_debug = data.relative_angle;
}

/**
 * @brief 计算并写入本周期角度环目标
 * @details 当前实现对驱动器的写入分两部分：
 *          - SetRef()：把参考位置同步为当前相对角度，保证角度误差为 0
 *            （角度环增益为 0 时不起作用，仅为后续启用角度环预留）；
 *          - SetTorqueFeedforward()：本周期真正的力矩输出，
 *            会按 yaw_direction 换算到电机坐标系。
 * @note 本函数仅在 output_allowed 有效时调用。
 */
// void Xyaw::XYawMotionPlan()
// {
//     target_angle = LimitTarget(target_angle);
//
//     if (!Xyaw_target_speed_ff_initialized)
//     {
//         // 首次运行只建立历史目标，不制造速度突变。
//         Xyaw_previous_target_angle = target_angle;
//         Xyaw_target_speed_feedforward = 0.0f;
//         Xyaw_target_speed_ff_initialized = true;
//     }
//     else
//     {
//         float target_angle_speed =
//     (target_angle - Xyaw_previous_target_angle) /
//     XYAW_CONTROL_PERIOD;
//
//         Xyaw_target_speed_feedforward = Constrain(
//             XYAW_SPEED_FF_GAIN * target_angle_speed,
//             -XYAW_MAX_SPEED_FEEDFORWARD,
//              XYAW_MAX_SPEED_FEEDFORWARD);
//
//         // 到达最小限位时，禁止继续向负方向输出速度前馈
//         if (limit_state == Xyaw_4310::LimitState::MIN_LIMIT &&
//             Xyaw_target_speed_feedforward < 0.0f)
//         {
//             Xyaw_target_speed_feedforward = 0.0f;
//         }
//
//         // 到达最大限位时，禁止继续向正方向输出速度前馈
//         if (limit_state == Xyaw_4310::LimitState::MAX_LIMIT &&
//             Xyaw_target_speed_feedforward > 0.0f)
//         {
//             Xyaw_target_speed_feedforward = 0.0f;
//         }
//
//         Xyaw_previous_target_angle = target_angle;
//     }
//
//     // 角度 PID 仍使用原目标；
//     // 驱动器通过 speed_feedforward_ptr 叠加速度前馈。
//     motor->SetRef(target_angle);
// }

void Xyaw::XYawMotionPlan()
{
    target_angle = LimitTarget(target_angle);

    // 软件相对角度 → 电机原始位置坐标。
    // 使用同一次反馈更新得到的原始角度、相对角度。
    const float motor_target =
        data.motor_angle +
        Xyaw_direction * (target_angle - data.relative_angle);

    // 超出 MIT 位置协议范围时停止，避免被底层截断。
    if (!std::isfinite(motor_target) ||
        motor_target < XYaw_MIT_Position_Min ||
        motor_target > XYaw_MIT_Position_Max)
    {
        SetEnable(false);
        return;
    }

    motor->SetMITGains(XYaw_MIT_Kp, XYaw_MIT_Kd);

    // 固定角度测试：目标速度和前馈力矩均为 0。
    motor->SetVelocityLimit(0.0f);
    motor->SetTorqueFeedforward(0.0f);

    motor->SetPositionRef(motor_target);
}

/**
 * @brief 根据状态决定实际输出许可
 * @details 允许输出的条件（全部满足）：
 *          - 上层已请求输出；
 *          - 轴已就绪（在线、零位、限位、速度上限均有效）；
 *          - 驱动器状态码无故障（< 0x08U）；
 *          - MOS 与转子温度均未超过阈值；
 *          - 实际角度未越过机械外侧边界（不含余量的原始边界）。
 *          一旦越过边界，立即撤销上层请求，避免边界附近反复通断。
 */
void Xyaw::XYaw_SafetyCheck()
{
    bool allowed =
       enable_requested &&
       IsReady() &&
       GetMotorState() < 0x08U &&
       data.mos_temperature < XYaw_Mos_Max_Temperature &&
       data.rotor_temperature < XYaw_Rotor_Max_Temperature;

    if (allowed && !target_valid)
    {
        ResetTargetToCurrent();
        allowed = target_valid;
    }

    output_allowed = allowed;

    if (!output_allowed)
    {
        // 禁止输出时清空目标、速度与力矩前馈，
        // 并关闭驱动器使能，确保机构不会残留力矩。
        target_valid = false;
        target_speed = 0.0f;
        Xyaw_target_speed_feedforward = 0.0f;
        Xyaw_target_speed_ff_initialized = false;

        motor->SetTorqueFeedforward(0.0f);
        motor->SetEnable(false);
        return;
    }

    motor->SetEnable(true);
}

/**
 * @brief 设置上层输出请求
 * @details 允许输出只是"请求"，真正输出仍由 SafetyCheck() 决定。
 *          关闭时立即清空所有控制量与目标，并直接关闭驱动器使能，
 *          不等待下一个控制周期。
 * @param enable true 请求输出；false 撤销请求并立即停止
 */
void Xyaw::SetEnable(bool enable)
{
    enable_requested = enable;

    if (!enable)
    {
        output_allowed = false;
        target_valid = false;
        target_speed = 0.0f;
        torque_feedforward = 0.0f;
        Xyaw_target_speed_feedforward = 0.0f;
        Xyaw_target_speed_ff_initialized = false;

        if (motor != nullptr)
        {
            motor->SetTorqueFeedforward(0.0f);
            motor->SetEnable(false);
        }
    }
}

/**
 * @brief 设置相对机械零位的目标角度
 * @param angle 目标角度，单位 rad
 * @details 轴未就绪或入参非有限值时直接忽略；有效目标会被限制到带余量的
 *          机械范围内，并清除速度目标（位置直控优先）。
 */
void Xyaw::SetTargetAngle(float angle)
{
    if (!IsReady() || !std::isfinite(angle))
        return;

    target_angle = LimitTarget(angle);
    target_speed = 0.0f;
    target_valid = true;
}

/**
 * @brief 在当前目标上增加角度
 * @param delta_angle 角度增量，单位 rad
 * @details 无有效目标时先以当前实际角度重建目标，再叠加增量，
 *          避免首次调用时从 0 角度开始跳变。
 */
void Xyaw::AddTargetAngle(float delta_angle)
{
    if (!IsReady() || !std::isfinite(delta_angle))
        return;

    if (!target_valid)
        ResetTargetToCurrent();

    if (!target_valid)
        return;

    SetTargetAngle(target_angle + delta_angle);
}

/**
 * @brief 将目标角速度积分为位置目标
 * @param speed 目标角速度，单位 rad/s
 * @param dt    本次控制周期，单位 s
 * @details 速度先按 max_speed 限幅，再累加到目标角度；
 *          到达限位且仍向外运动时清零速度目标，避免目标持续越界累积。
 * @note 入参非法、轴未就绪或积分结果非有限值时直接返回。
 */
void Xyaw::SetTargetSpeed(float speed, float dt)
{
    if (!IsReady() ||
        !std::isfinite(speed) ||
        !std::isfinite(dt) ||
        dt <= 0.0f)
    {
        return;
    }

    if (!target_valid)
        ResetTargetToCurrent();

    if (!target_valid)
        return;

    speed = Constrain(speed, -max_speed, max_speed);

    const float next_angle = target_angle + speed * dt;
    if (!std::isfinite(next_angle))
        return;

    SetTargetAngle(next_angle);

    target_speed = speed;

    // 已经到达目标限位，不再积累向外的速度目标。
    if ((target_angle <= GetMinAngle() && speed < 0.0f) ||
        (target_angle >= GetMaxAngle() && speed > 0.0f))
    {
        target_speed = 0.0f;
    }
}

/**
 * @brief 将目标同步到当前实际角度
 * @details 用于首次使能、保护恢复后消除位置阶跃，避免机构突然动作。
 *          轴未就绪时标记目标无效。
 */
void Xyaw::ResetTargetToCurrent()
{
    if (!IsReady())
    {
        target_valid = false;
        return;
    }

    target_angle = LimitTarget(data.relative_angle);
    target_speed = 0.0f;
    target_valid = true;
    Xyaw_target_speed_feedforward = 0.0f;
    Xyaw_target_speed_ff_initialized = false;
}

/**
 * @brief 将当前机械中心设为软件零位
 * @details 记录当前编码器连续角度为零点，复位相对角度、目标与力矩前馈，
 *          并关闭驱动器使能。之后必须重新 SetEnable(true) 才会输出。
 * @return true 标定成功；false 正在输出、电机离线或反馈无效
 * @note 不向电机发送永久编码器置零命令。
 */
bool Xyaw::SetCurrentAsZero()
{
    // 标定必须在禁止输出、电机在线时进行。
    if (enable_requested || output_allowed || !IsOnline())
        return false;

    XYaw_UpdateMeasure();

    const float motor_total_angle = GetMotorTotalAngle();
    if (!std::isfinite(motor_total_angle))
        return false;

    zero_motor_total_angle = motor_total_angle;
    zero_position_valid = true;

    data.relative_angle = 0.0f;
    target_angle = 0.0f;
    target_speed = 0.0f;
    torque_feedforward = 0.0f;
    target_valid = false;
    Xyaw_target_speed_feedforward = 0.0f;
    Xyaw_target_speed_ff_initialized = false;

    motor->SetRef(0.0f);
    motor->SetTorqueFeedforward(0.0f);
    motor->SetEnable(false);

    // 零位变化后，限位状态需要按新坐标系重新判断。
    UpdateLimitState();

    return true;
}

/**
 * @brief 配置机械角度边界和内侧预留余量
 * @param min_value 机械最小角度，单位 rad
 * @param max_value 机械最大角度，单位 rad
 * @param margin    内侧安全余量，单位 rad
 * @return true 配置成功；false 参数非法或当前正在输出
 * @details 有效区间为 [min_value + margin, max_value - margin]，
 *          要求 min < max、margin >= 0，且有效区间必须包含机械中心 0。
 */
bool Xyaw::SetAngleLimits(float min_value,
                         float max_value,
                         float margin)
{
    // 标定参数仅在禁止输出时修改。
    if (enable_requested || output_allowed)
        return false;

    if (!std::isfinite(min_value) ||
        !std::isfinite(max_value) ||
        !std::isfinite(margin) ||
        margin < 0.0f ||
        min_value >= max_value)
    {
        return false;
    }

    const float effective_min = min_value + margin;
    const float effective_max = max_value - margin;

    // 余量过大导致区间反转时视为非法配置。
    if (!std::isfinite(effective_min) ||
        !std::isfinite(effective_max) ||
        effective_min >= effective_max)
    {
        return false;
    }

    // 本设计将机械中心定义为 0，要求 0 位于有效范围内。
    if (effective_min > 0.0f || effective_max < 0.0f)
        return false;

    min_angle = min_value;
    max_angle = max_value;
    limit_margin = margin;
    limits_configured = true;

    // 已有目标需要按新范围重新限幅，限位状态同步刷新。
    target_angle = LimitTarget(target_angle);
    UpdateLimitState();

    return true;
}

/**
 * @brief 设置目标角速度上限
 * @param speed 最大角速度，单位 rad/s
 * @return true 设置成功；false 非有限值、非正或超过 MIT 协议速度量程
 * @note 该值同时决定轴是否"就绪"：未配置有效值时不允许输出。
 */
bool Xyaw::SetMaxSpeed(float speed)
{
    if (!std::isfinite(speed) ||
        speed <= 0.0f ||
        speed > XYaw_MIT_Velocity_Max)
    {
        return false;
    }

    max_speed = speed;

    // 新上限可能低于当前速度目标，需要立即收敛。
    target_speed = Constrain(target_speed, -max_speed, max_speed);

    return true;
}

/**
 * @brief 设置机构正方向下的力矩前馈
 * @param torque 力矩前馈，单位 N*m
 * @details 入参按 MIT 力矩量程限幅后保存，实际下发时再乘方向系数；
 *          非有限值直接忽略，保留上一次有效值。
 */
void Xyaw::SetTorqueFeedforward(float torque)
{
    if (!std::isfinite(torque))
        return;

    torque_feedforward =
        Constrain(torque, -XYaw_MIT_Torque_Max, XYaw_MIT_Torque_Max);
}

/**
 * @brief 根据实际机械角度更新限位状态
 * @details 仅在限位已配置、零位有效且反馈有限时才判断；
 *          使用 LIMIT_EPSILON 容差，避免边界附近状态反复跳变。
 */
void Xyaw::UpdateLimitState()
{

    limit_state = Xyaw_4310::LimitState::NONE;

    if (!limits_configured ||
        !zero_position_valid ||
        !std::isfinite(data.relative_angle))
    {
        return;
    }

    if (data.relative_angle <= GetMinAngle() + LIMIT_EPSILON)
    {
        limit_state = Xyaw_4310::LimitState::MIN_LIMIT;
    }
    else if (data.relative_angle >= GetMaxAngle() - LIMIT_EPSILON)
    {
        limit_state = Xyaw_4310::LimitState::MAX_LIMIT;
    }
}

/**
 * @brief 将目标限制到有效机械角度范围
 * @param angle 待限幅角度，单位 rad
 * @return 限幅后的角度；限位未配置时返回 0（此时禁止输出，保持零目标最安全）
 */
float Xyaw::LimitTarget(float angle) const
{
    if (!limits_configured)
        return 0.0f;

    return Constrain(angle, GetMinAngle(), GetMaxAngle());
}

/**
 * @brief 获取驱动器连续编码器角度
 * @return 连续角度，单位 rad；电机离线时返回 NaN
 * @details 由单圈位置加上圈数乘以协议位置跨度得到；
 *          读取时进入短临界区，保证 position 与 total_round 来自同一帧。
 */

float Xyaw::GetMotorTotalAngle() const
{
    if (!IsOnline())
        return std::numeric_limits<float>::quiet_NaN();

    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const Motor::DM4310Measure measure = motor->GetMeasure();
    __set_PRIMASK(irq_state);

    if (!std::isfinite(measure.position))
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    return measure.position +
           static_cast<float>(measure.total_round) *
               (XYaw_MIT_Position_Max - XYaw_MIT_Position_Min);
}

/**
 * @brief 通用数值限幅
 * @param value 输入值
 * @param min   下限
 * @param max   上限
 * @return 限幅到 [min, max] 的值
 */
float Xyaw::Constrain(float value, float min, float max)
{
    if (value < min)
        return min;

    if (value > max)
        return max;

    return value;
}

/**
 * @brief 状态及数据读取接口
 * @details 以下接口均为只读查询，不改变控制状态，可被任意任务调用。
 */
bool Xyaw::IsEnabled() const
{
    return output_allowed;
}

/**
 * @brief 是否已完成初始化
 * @return true 电机注册成功
 */
bool Xyaw::IsInitialized() const
{
    return initialized;
}

/**
 * @brief 电机通信是否在线
 * @return true 驱动器反馈未超时
 */
bool Xyaw::IsOnline() const
{
    return initialized &&
           motor != nullptr &&
           motor->GetOnlineStatus() == Motor::OnlineState::ONLINE;
}

/**
 * @brief 轴是否处于可控制状态
 * @details 要求同时满足：已初始化、在线、软件零位有效、限位已配置、
 *          速度上限有效，且角度、速度、温度反馈均为有限值。
 * @return true 可以接受目标并输出
 */
bool Xyaw::IsReady() const
{
    return initialized &&
           IsOnline() &&
           zero_position_valid &&
           limits_configured &&
           std::isfinite(max_speed) &&
           max_speed > 0.0f &&
           std::isfinite(data.relative_angle) &&
           std::isfinite(data.real_speed) &&
           std::isfinite(data.mos_temperature) &&
           std::isfinite(data.rotor_temperature);
}

/**
 * @brief 获取驱动器故障码
 * @return 反馈帧高 4 位的状态/错误码，0 表示无故障；电机为空时返回 0
 */
uint8_t Xyaw::GetMotorState() const
{
    return motor == nullptr ? 0U : motor->GetErrorCode();
}

/** @brief 获取小 yaw 轴实时状态数据 */
const Xyaw_4310::XyawData& Xyaw::GetData() const
{
    return data;
}

/** @brief 获取相对机械零位的连续角度，单位 rad */
float Xyaw::GetRelativeAngle() const
{
    return data.relative_angle;
}

/** @brief 获取实际角速度，单位 rad/s */
float Xyaw::GetRealSpeed() const
{
    return data.real_speed;
}

/** @brief 获取当前目标角度，单位 rad（内部保存的是已限幅的目标） */
float Xyaw::GetTargetAngle() const
{
    return target_angle;
}

/** @brief 获取有效最小角度（含安全余量），单位 rad */
float Xyaw::GetMinAngle() const
{
    return min_angle + limit_margin;
}

/** @brief 获取有效最大角度（含安全余量），单位 rad */
float Xyaw::GetMaxAngle() const
{
    return max_angle - limit_margin;
}

/** @brief 获取当前限位状态 */
Xyaw_4310::LimitState Xyaw::GetLimitState() const
{
    return limit_state;
}
