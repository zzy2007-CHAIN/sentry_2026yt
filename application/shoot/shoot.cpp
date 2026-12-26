/**
 * @file shoot.cpp
 * @brief 双 M3508 摩擦轮控制器与 I6x 遥控集成实现。
 *
 * 摩擦轮采用 MCU 速度环加电调内部电流环的控制方式。Shoot 负责速度给定、
 * 在线与温度保护以及电机报文准备；遥控入口 UpdateI6xRemote() 根据 VRA、
 * VRB 和拨杆状态生成摩擦轮与拨弹盘命令，并在轮速达到目标后允许拨弹。
 *
 * @note Shoot::RunControl() 只计算速度环，不发送 CAN。当前遥控流程随后会
 *       调用 boost::RunControl()，由其中的 TransmitAll() 统一发送各 DJI 电机报文。
 */
#include "shoot.h"
#include "i6x_control.hpp"
#include "boost.h"

/**
 * @brief 注册左右两个 M3508 摩擦轮电机并初始化速度环配置。
 * @details 两个电机共用同一份速度环配置，仅 CAN ID 不同。任一电机注册失败
 *          都会关闭已注册电机的输出并保持 initialized=false，后续可再次重试。
 */
void Shoot::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DJIMotorManager::Instance();
    Motor::MotorInitConfig friction_conf{};
    friction_conf.motor_type = Motor::MotorType::M3508;
    friction_conf.controller_setting = {
        .outer_loop_type = Motor::LoopType::SPEED_LOOP,
        .close_loop_type_mask =
            static_cast<uint8_t>(Motor::LoopType::SPEED_LOOP),
        .feedforward_mask = Motor::FeedforwardType::NONE,
        // 直接在原始编码器坐标下控制，
        // 左右方向通过目标速度的正负设置。
        .motor_reverse_flag = Motor::Direction::NORMAL,
        .feedback_reverse_flag = Motor::Direction::NORMAL,
        .angle_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
        .speed_feedback_source = Motor::FeedbackSource::MOTOR_FEED,
    };

    // 摩擦轮不使用角度环。
    friction_conf.angle_pid_config = {};

    // 输入速度误差，rad/s；输出电流，A。
    // 当前 P/I/D 均为 0，仅保留最大输出限幅，闭环参数需按机构实际调试。
    friction_conf.speed_pid_config = {
        .kp = 2.4f,
        .ki = 0.1f,
        .kd = 0.0f,
        .max_out = MAX_CURRENT,
    };

    // 电调内部完成电流控制，MCU 不额外配置电流 PID。
    friction_conf.current_pid_config = {};

    friction_conf.power_limit_mode = Motor::PowerLimitStatus::NORMAL;
    friction_conf.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan1,
        .tx_id = LEFT_MOTOR_ID,
        .rx_id = 0,  // DJIMotorManager 根据拨码计算
        .callback = nullptr,
        .owner_id = nullptr,
    };

    // 左电机尚未注册时才初始化，避免重复注册。
    if (left_motor == nullptr) {
        left_motor = manager.Init(friction_conf);
    }

    // 右电机使用相同配置，只替换电调拨码 ID。
    if (right_motor == nullptr) {
        friction_conf.can_config.tx_id = RIGHT_MOTOR_ID;
        right_motor = manager.Init(friction_conf);
    }

    // 任一电机初始化失败都不能只驱动单边摩擦轮。
    if (left_motor == nullptr || right_motor == nullptr)
    {
        if (left_motor != nullptr)
            left_motor->SetEnable(false);

        if (right_motor != nullptr)
            right_motor->SetEnable(false);

        return;
    }

    // 初始化成功后先清零给定并禁止输出，等待上层 SetEnable()。
    left_motor->SetRef(0.0f);
    right_motor->SetRef(0.0f);

    left_motor->SetEnable(false);
    right_motor->SetEnable(false);

    initialized = true;
}

/**
 * @brief 固定周期控制入口：保护、目标计算和两个电机的速度环计算。
 * @details 先调用 Update() 刷新反馈并处理保护/目标，再对两个电机各执行一次
 *          ControlTick()。
 * @note 本函数不发送 CAN。当前遥控流程中，紧随其后的 boost::RunControl()
 *       会调用 TransmitAll()，从而把本周期两个摩擦轮的控制量一并发送。
 */
void Shoot::RunControl()
{
    if (!initialized)
        return;

    Update();

    // 每周期各计算一次速度环，不执行 CAN 发送。
    left_motor->ControlTick();
    right_motor->ControlTick();
}

/**
 * @brief 刷新反馈、执行保护检查，并在许可时计算摩擦轮目标。
 * @details 先读取电机反馈并更新安全状态；若保护不允许输出，则直接返回；
 *          否则由 ShootMotionPlan() 写入速度给定并使能电机。
 */
void Shoot::Update()
{
    if (!initialized)
        return;

    UpdateMeasure();
    SafetyCheck();

    // 保护关闭时会清零给定并禁用电机，此处不再覆盖保护结果。
    if (!output_allowed)
        return;

    ShootMotionPlan();
}

/**
 * @brief 设置摩擦轮输出许可。
 * @param enable true 记录输出请求，实际输出由后续 Update() 检查；false 立即关闭。
 * @details 关闭时清零目标速度、电机给定和输出使能，避免残留速度继续旋转。
 */
void Shoot::SetEnable(bool enable)
{
    enable_requested = enable;

    if (!enable)
    {
        // 立即撤销许可和目标，并关闭两个电机。
        output_allowed = false;
        target_speed = 0.0f;

        if (left_motor != nullptr)
        {
            left_motor->SetRef(0.0f);
            left_motor->SetEnable(false);
        }

        if (right_motor != nullptr)
        {
            right_motor->SetRef(0.0f);
            right_motor->SetEnable(false);
        }
    }
}

/**
 * @brief 设置摩擦轮目标转速大小。
 * @param speed 目标转速，单位 rad/s，按电机转子侧计算；必须为非负有限值。
 * @details 只负责设置大小，左右转动方向由 LEFT_DIRECTION/RIGHT_DIRECTION
 *          在输出时决定。非法输入会被忽略，沿用上一次有效目标。
 */
void Shoot::SetTargetSpeed(float speed)
{
    // 拒绝负数和 NaN/Inf，避免错误目标进入速度环。
    if (!std::isfinite(speed) || speed < 0.0f)
        return;

    target_speed = speed;
}

/**
 * @brief 判断左右两个摩擦轮电机是否都在线。
 * @return true 表示初始化完成、两个电机对象有效且均报告在线。
 * @note 本函数不检查反馈数值和温度，完整输出许可由 SafetyCheck() 判断。
 */
bool Shoot::IsOnline() const
{
    return initialized &&
           left_motor != nullptr &&
           right_motor != nullptr &&
           left_motor->GetOnlineStatus() ==
               Motor::OnlineState::ONLINE &&
           right_motor->GetOnlineStatus() ==
               Motor::OnlineState::ONLINE;
}

/**
 * @brief 在短临界区内读取两个电机的测量值并写入 data。
 * @details 复制期间关闭中断，防止 CAN 接收中断在读取左右电机数据时更新测量值；
 *          复制完成后恢复进入前的 PRIMASK 状态。
 */
void Shoot::UpdateMeasure()
{
    // 在短临界区内复制反馈，避免读取时被 CAN 中断更新。
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();

    const Motor::DJIMeasure left_measure =
        left_motor->GetMeasure();

    const Motor::DJIMeasure right_measure =
        right_motor->GetMeasure();

    // 恢复进入临界区前的中断状态，而不是无条件开中断。
    __set_PRIMASK(irq_state);

    // speed_rads 为转子速度，不是除以减速比后的轴端速度。
    data.left_speed = left_measure.speed_rads;
    data.right_speed = right_measure.speed_rads;

    data.left_current = left_measure.real_current;
    data.right_current = right_measure.real_current;

    data.left_temperature = left_measure.temperature;
    data.right_temperature = right_measure.temperature;
}

/**
 * @brief 检查使能请求、在线状态、反馈有效性和温度保护。
 * @details 所有条件同时满足才将 output_allowed 置为 true；否则清零两个电机
 *          给定并关闭输出。温度比较使用严格小于 MAX_TEMPERATURE，达到或超过
 *          阈值即视为过温。
 */
void Shoot::SafetyCheck()
{
    output_allowed =
        enable_requested &&
        IsOnline() &&
        std::isfinite(data.left_speed) &&
        std::isfinite(data.right_speed) &&
        std::isfinite(data.left_current) &&
        std::isfinite(data.right_current) &&
        data.left_temperature < MAX_TEMPERATURE &&
        data.right_temperature < MAX_TEMPERATURE;

    if (!output_allowed)
    {
        // 任一保护条件不满足，立即撤销两个电机的给定和使能。
        left_motor->SetRef(0.0f);
        right_motor->SetRef(0.0f);

        left_motor->SetEnable(false);
        right_motor->SetEnable(false);
    }
}

/**
 * @brief 按左右安装方向把目标速度写入两个摩擦轮并使能输出。
 * @details 速度给定取方向符号与目标大小的乘积；本函数只更新控制参考，
 *          CAN 发送由上层统一完成。
 */
void Shoot::ShootMotionPlan()
{
    // 左右方向相反时，通过方向系数得到符号相反的速度给定。
    left_motor->SetRef(
        LEFT_DIRECTION * target_speed);

    right_motor->SetRef(
        RIGHT_DIRECTION * target_speed);

    // 保护已通过，允许两个电机按照给定转动。
    left_motor->SetEnable(true);
    right_motor->SetEnable(true);
}

/**
 * @brief 根据 I6x 遥控输入更新摩擦轮和拨弹盘控制。
 * @param rc 本周期遥控通道快照。
 * @param run 整车运行许可，遥控在线且未急停时为 true。
 * @param dt 控制周期，单位 s。
 * @details VRA 推满时启动摩擦轮并允许拨弹；VRB 推满表示请求连发，同时用其
 *          上升沿记录触发。拨杆 C 变化、VRA 关闭或 VRB 回中时清除触发状态。
 *          摩擦轮达到目标转速的 90% 且 VRB 仍保持高位时，向 boost 下发连发命令。
 * @note 本函数每周期调用 booster.RunControl()，由其中的 TransmitAll() 发送本周期
 *       摩擦轮和拨弹盘的 CAN 报文；若 boost 未初始化成功，该发送不会发生。
 */
void Shoot::UpdateI6xRemote(const FSi6XConfig::Output& rc, bool run, float dt)
{
    Init();

    auto& booster = boost::Instance();
    booster.Init();

    const float vra = I6xControl::Knob(rc.channel[FSi6XConfig::VRA]);
    const float vrb = I6xControl::Knob(rc.channel[FSi6XConfig::VRB]);
    const bool shoot_enable = run && 0.9 <= vra && vra <= 1.0f;

    SetEnable(shoot_enable);
    SetTargetSpeed(shoot_enable ? I6xControl::kWheelSpeed : 0.0f);
    RunControl();

    const auto& feedback = GetData();
    const float target = GetTargetSpeed();
    const float tolerance = 0.1f * target;

    const bool wheel_ready =
        IsEnabled() && target > 0.0f &&
        std::fabs(feedback.left_speed - LEFT_DIRECTION * target) < tolerance &&
        std::fabs(feedback.right_speed - RIGHT_DIRECTION * target) < tolerance;

    const auto swc = rc.switch_position[FSi6XConfig::SWC];

    const bool burst_mode =
        swc == FSi6XConfig::SWITCH_LOW;

    const bool single_mode =
        swc == FSi6XConfig::SWITCH_MID;

    const bool vrb_at_end = vrb >= 0.9f && vrb <= 1.0f;

    // 记录旋钮进入末端的上升沿。
    const bool vrb_rising =
        vrb_at_end && !boost_knob_was_at_end;

    boost_knob_was_at_end = vrb_at_end;

    const bool boost_allowed =
    wheel_ready &&
    vrb_at_end &&
    booster.IsReady() &&
    (burst_mode || single_mode);

    // 退出单发、撤销许可或拨弹电机掉线时，清除单发状态。
    if (!single_mode || !boost_allowed)
    {
        boost_single_active = false;
    }
    else if (vrb_rising)
    {
        boost_single_active = true;
    }

    // 单发状态更新后，再计算本周期输出许可。
    const bool boost_enable =
        boost_allowed &&
        (burst_mode || boost_single_active);

    Shoot_Ctrl_Cmd_s fire{};
    fire.shoot_mode = boost_enable ? SHOOT_ON : SHOOT_OFF;
    fire.friction_mode =
        shoot_enable ? FRICTION_ON : FRICTION_OFF;
    fire.fire_enable = boost_enable;
    fire.shoot_rate =
        I6xControl::kBurstRotorSpeed / boost::ONE_BULLET_ANGLE;

    fire.load_mode = LOAD_STOP;

    if (boost_enable)
    {
        fire.load_mode =
            single_mode ? LOAD_1_BULLET : LOAD_BURSTFIRE;
    }

    booster.SetCommand(fire);
    booster.SetEnable(boost_enable);
    booster.RunControl(dt);
}


/**
 * @brief 遥控任务单步入口：把共享遥控状态送入 Shoot 的遥控控制流程。
 * @details 在非上位机模式下由 RobotNavigationControlStep() 每周期调用；调用前
 *          I6xControl::UpdateInput() 已刷新遥控、IMU、周期和运行许可。
 */
void ShootI6xRemoteTaskStep()
{
    const auto& state = I6xControl::GetState();
    Shoot::Instance().UpdateI6xRemote(state.rc, state.run, state.dt);
}
