#include "shoot.h"
#include "i6x_control.hpp"
#include "boost.h"

/**
 * @brief 初始化两个 M3508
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

    friction_conf.angle_pid_config = {};

    // 输入速度误差，rad/s；输出电流，A。
    friction_conf.speed_pid_config = {
        .kp = 0.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = MAX_CURRENT,
    };

    // 电调内部完成电流控制，MCU 不额外配置电流 PID。
    friction_conf.current_pid_config = {};

    friction_conf.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan1,  // 按实际接线修改
        .tx_id = 0x00,
        .rx_id = 0x00,            // 管理器自动计算反馈 ID
        .callback = nullptr,
        .owner_id = nullptr,
    };

    friction_conf.power_limit_mode =
        Motor::PowerLimitStatus::NORMAL;

    // 注册左摩擦轮。
    left_motor = manager.Init(friction_conf);

    // 注册右摩擦轮，独立对象、独立 PID、独立反馈。
    friction_conf.can_config.tx_id = 0x0;
    right_motor = manager.Init(friction_conf);

    if (left_motor == nullptr || right_motor == nullptr)
    {
        if (left_motor != nullptr)
            left_motor->SetEnable(false);

        if (right_motor != nullptr)
            right_motor->SetEnable(false);

        return;
    }

    left_motor->SetRef(0.0f);
    right_motor->SetRef(0.0f);

    left_motor->SetEnable(false);
    right_motor->SetEnable(false);

    initialized = true;
}

/**
 * @brief 固定周期控制入口
 */
void Shoot::RunControl()
{
    if (!initialized)
        return;

    Update();

    // 每周期各计算一次速度环。
    left_motor->ControlTick();
    right_motor->ControlTick();
}

/**
 * @brief 更新反馈、保护与目标
 */
void Shoot::Update()
{
    if (!initialized)
        return;

    UpdateMeasure();
    SafetyCheck();

    if (!output_allowed)
        return;

    ShootMotionPlan();
}

/**
 * @brief 设置输出许可
 */
void Shoot::SetEnable(bool enable)
{
    enable_requested = enable;

    if (!enable)
    {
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
 * @brief 设置目标速度大小，单位 rad/s
 */
void Shoot::SetTargetSpeed(float speed)
{
    if (!std::isfinite(speed) || speed < 0.0f)
        return;

    target_speed = speed;
}

/**
 * @brief 判断两个电机是否均在线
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
 * @brief 读取电机反馈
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
 * @brief 在线、反馈有效性与温度保护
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
        left_motor->SetRef(0.0f);
        right_motor->SetRef(0.0f);

        left_motor->SetEnable(false);
        right_motor->SetEnable(false);
    }
}

/**
 * @brief 写入两个摩擦轮的速度目标
 */
void Shoot::ShootMotionPlan()
{
    left_motor->SetRef(
        LEFT_DIRECTION * target_speed);

    right_motor->SetRef(
        RIGHT_DIRECTION * target_speed);

    left_motor->SetEnable(true);
    right_motor->SetEnable(true);
}

void Shoot::UpdateI6xRemote(
    const FSi6XConfig::Output& rc,
    bool run,
    float dt)
{
    Init();

    auto& state = I6xControl::GetState();
    auto& booster = boost::Instance();
    booster.Init();

    const auto& sw = rc.switch_position;
    const float vra =
        I6xControl::Knob(rc.channel[FSi6XConfig::VRA]);

    const bool single_mode =
        sw[FSi6XConfig::SWC] == I6xControl::kUp;
    const bool burst_mode =
        sw[FSi6XConfig::SWC] == FSi6XConfig::SWITCH_MID;
    const bool shoot_enable =
        run &&
        sw[FSi6XConfig::SWD] == I6xControl::kDown;

    // 急停、D 拨杆关闭或切换 C 模式时，取消未完成的单发流程。
    if (!run ||
        !shoot_enable ||
        sw[FSi6XConfig::SWC] != state.previous_c)
    {
        state.single_armed = false;
        state.reached_end = false;
        state.pending = false;
        state.shooting = false;
        state.previous_c = sw[FSi6XConfig::SWC];
    }

    // C 在上：VRA 起点 -> 终点 -> 起点，完成一次流程后请求单发。
    if (shoot_enable && single_mode)
    {
        if (vra < 0.05f &&
            !state.pending &&
            !state.shooting)
        {
            if (state.reached_end)
            {
                state.pending = true;
                state.reached_end = false;
            }
            else
            {
                state.single_armed = true;
            }
        }

        if (state.single_armed &&
            vra > 0.95f &&
            !state.pending &&
            !state.shooting)
        {
            state.reached_end = true;
            state.single_armed = false;
        }
    }

    // D 下位控制摩擦轮开关，和 C/VRA 拨弹模式分开。
    SetEnable(shoot_enable);
    SetTargetSpeed(
        shoot_enable ? I6xControl::kWheelSpeed : 0.0f);
    RunControl();

    // 摩擦轮达到目标转速的 90% 后才允许拨弹。
    const auto& speed = GetData();
    const bool wheel_ready =
        shoot_enable &&
        IsEnabled() &&
        std::fabs(std::fabs(speed.left_speed) -
                  I6xControl::kWheelSpeed) <
            I6xControl::kWheelSpeed * 0.1f &&
        std::fabs(std::fabs(speed.right_speed) -
                  I6xControl::kWheelSpeed) <
            I6xControl::kWheelSpeed * 0.1f;

    Shoot_Ctrl_Cmd_s fire{};
    fire.load_mode = LOAD_STOP;
    fire.shoot_mode = wheel_ready ? SHOOT_ON : SHOOT_OFF;
    fire.friction_mode =
        shoot_enable ? FRICTION_ON : FRICTION_OFF;
    fire.fire_enable = wheel_ready;
    fire.shoot_rate =
        I6xControl::kBurstRotorSpeed /
        boost::ONE_BULLET_ANGLE;

    if (wheel_ready && booster.IsReady())
    {
        if (single_mode)
        {
            if (state.pending)
            {
                state.pending = false;
                state.shooting = true;
            }

            // 保持单发命令直到拨弹盘到位。
            if (state.shooting)
                fire.load_mode = LOAD_1_BULLET;
        }
        else if (burst_mode)
        {
            // C 在中：不用 VRA 门控，按固定速度连续拨弹。
            fire.load_mode = LOAD_BURSTFIRE;
        }
    }
    else if (state.shooting)
    {
        state.shooting = false;
    }

    booster.SetCommand(fire);
    booster.SetEnable(wheel_ready);
    booster.RunControl(dt);

    // 单发目标到位且拨弹盘停止后，结束本次单发。
    const auto& feed = booster.GetData();
    if (state.shooting &&
        booster.IsReady() &&
        std::fabs(feed.target_angle - feed.angle) < 0.1f &&
        std::fabs(feed.speed) < 1.0f)
    {
        state.shooting = false;
    }
}

void ShootI6xRemoteTaskStep()
{
    const auto& state = I6xControl::GetState();
    Shoot::Instance().UpdateI6xRemote(state.rc, state.run, state.dt);
}
