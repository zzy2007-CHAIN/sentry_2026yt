//
// Created by LENOVO on 2026/11/2.
//

#include "boost.h"

#include "boost.h"
#include "fdcan.h"

#include <cmath>

void boost::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DJIMotorManager::Instance();

    Motor::MotorInitConfig config{};

    config.motor_type = Motor::MotorType::M2006;

    /*
     * 拨弹盘采用角度环 + 速度环级联。
     *
     * 连发时：
     *   目标角度持续积分；
     *   角度环输出目标速度；
     *   速度环输出电流。
     *
     * 单发时：
     *   目标角度增加一发对应的角度；
     *   角度环负责转到目标位置。
     */
    config.controller_setting = {
        .outer_loop_type = Motor::LoopType::ANGLE_LOOP,

        .close_loop_type_mask =
            static_cast<uint8_t>(Motor::LoopType::ANGLE_LOOP) |
            static_cast<uint8_t>(Motor::LoopType::SPEED_LOOP),

        .feedforward_mask = Motor::FeedforwardType::NONE,
        .motor_reverse_flag = Motor::Direction::NORMAL,
        .feedback_reverse_flag = Motor::Direction::NORMAL,

        .angle_feedback_source = Motor::FeedbackSource::OTHER_FEED,
        .speed_feedback_source = Motor::FeedbackSource::OTHER_FEED,
    };

    config.angle_pid_config = {
        .kp = ANGLE_KP,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = ANGLE_MAX_SPEED,
    };

    config.speed_pid_config = {
        .kp = SPEED_KP,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = SPEED_MAX_CURRENT,
    };

    config.current_pid_config = {};

    config.other_angle_feedback_ptr = &data.angle;
    config.other_speed_feedback_ptr = &data.speed;

    config.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan1,

        // DJI 管理器使用 1~8 作为电机拨码 ID。
        .tx_id = 5,
        .rx_id = 0,
        .callback = nullptr,
        .owner_id = nullptr,
    };

    config.power_limit_mode = Motor::PowerLimitStatus::NORMAL;

    motor = manager.Init(config);

    if (motor == nullptr)
        return;

    motor->SetRef(0.0f);
    motor->SetEnable(false);

    initialized = true;
    enabled = false;
    command_enable = false;
    target_angle = 0.0f;
    data.state = Booster_2006::State::NORMAL;
}

void boost::RunControl(float dt)
{
    if (!initialized || motor == nullptr)
        return;

    Update(dt);

    /*
     * 每个 DJIMotor 只执行一次 ControlTick。
     * DJIMotorManager::TransmitAll() 会统一发送所有 DJI 电机。
     */
    motor->ControlTick();
    Motor::DJIMotorManager::Instance().TransmitAll();
}

void boost::Update(float dt)
{
    if (!initialized || motor == nullptr)
        return;

    UpdateMeasure();

    if (!command_enable || !IsReady())
    {
        SetEnable(false);
        return;
    }

    UpdateTarget(dt);
    if (!enabled)
        return;

    UpdateJamState(dt);
    data.target_angle = target_angle;
    motor->SetRef(target_angle);
}

void boost::SetCommand(const Shoot_Ctrl_Cmd_s& new_command)
{
    command = new_command;
}

void boost::SetEnable(bool enable)
{
    // 再次启动时以当前位置为基准，避免追赶旧目标。
    if (enable && !command_enable)
    {
        target_angle = data.angle;
        data.target_angle = target_angle;
        last_load_mode = LOAD_STOP;
    }

    command_enable = enable;

    if (!enable)
    {
        enabled = false;
        target_angle = data.angle;
        data.target_angle = target_angle;
        data.state = Booster_2006::State::NORMAL;
        jam_time = 0.0f;
        process_time = 0.0f;
        last_load_mode = LOAD_STOP;


        if (motor != nullptr)
        {
            motor->SetRef(target_angle);
            motor->SetEnable(false);
        }
    }
}

bool boost::IsOnline() const
{
    return initialized &&
           motor != nullptr &&
           motor->GetOnlineStatus() == Motor::OnlineState::ONLINE;
}

bool boost::IsReady() const
{
    return IsOnline() &&
           std::isfinite(data.angle) &&
           std::isfinite(data.speed) &&
           std::isfinite(data.current);
}

void boost::UpdateMeasure()
{
    if (!IsOnline())
    {
        enabled = false;
        data.online = false;
        return;
    }

    const Motor::DJIMeasure& measure = motor->GetMeasure();

    data.angle = measure.total_angle;
    data.speed = measure.speed_rads;
    data.current = measure.real_current;
    data.online = true;
}

void boost::UpdateTarget(float dt)
{
    if (!std::isfinite(dt) || dt <= 0.0f)
        return;

    if (!command_enable ||
        command.shoot_mode == SHOOT_OFF ||
        !command.fire_enable)
    {
        enabled = false;
        target_angle = data.angle;
        data.target_angle = target_angle;
        motor->SetEnable(false);
        return;
    }

    enabled = true;
    motor->SetEnable(true);

    switch (command.load_mode)
    {
        case LOAD_BURSTFIRE:
        {
            /*
             * 连发：按弹频积分目标角度。
             * shoot_rate 单位为发/s。
             */
            const float rate =
                command.shoot_rate > 0.0f
                    ? command.shoot_rate
                    : 0.0f;

            SetTargetSpeed(
                rate * ONE_BULLET_ANGLE,
                dt);

            last_load_mode = LOAD_BURSTFIRE;
            break;
        }

        case LOAD_1_BULLET:
        {
            /*
             * 只在进入单发模式时增加一次目标角度，
             * 防止命令持续保持时重复发射。
             */
            if (last_load_mode != LOAD_1_BULLET)
                AddOneBulletTarget();

            last_load_mode = LOAD_1_BULLET;
            break;
        }

        case LOAD_REVERSE:
        {
            SetTargetSpeed(BOOST_REVERSE_SPEED, dt);
            last_load_mode = LOAD_REVERSE;
            break;
        }

        case LOAD_STOP:
        default:
        {
            target_angle = data.angle;
            last_load_mode = LOAD_STOP;
            break;
        }
    }

    data.target_angle = target_angle;
}

void boost::UpdateJamState(float dt)
{
    if (!enabled)
    {
        data.state = Booster_2006::State::NORMAL;
        jam_time = 0.0f;
        process_time = 0.0f;
        return;
    }

    if (data.state == Booster_2006::State::PROCESS)
    {
        process_time += dt;

        /*
         * 处理期间保持回退目标。
         */
        target_angle = data.angle - JAM_BACK_ANGLE;

        if (process_time >= JAM_PROCESS_TIME)
        {
            process_time = 0.0f;
            jam_time = 0.0f;
            data.state = Booster_2006::State::NORMAL;
        }

        return;
    }

    if (data.state == Booster_2006::State::CONFIRM)
    {
        /*
         * 确认状态直接建立回退目标。
         */
        target_angle = data.angle - JAM_BACK_ANGLE;
        process_time = 0.0f;
        data.state = Booster_2006::State::PROCESS;
        return;
    }

    if (data.state == Booster_2006::State::JAM)
    {
        data.state = Booster_2006::State::CONFIRM;
        return;
    }

    /*
     * 正常状态下检测拨弹盘电流。
     */
    if (std::fabs(data.current) >= JAM_CURRENT_THRESHOLD)
    {
        jam_time += dt;

        if (jam_time >= JAM_CONFIRM_TIME)
        {
            jam_time = 0.0f;
            data.state = Booster_2006::State::JAM;
        }
    }
    else
    {
        jam_time = 0.0f;
        data.state = Booster_2006::State::NORMAL;
    }
}

void boost::SetTargetSpeed(float speed, float dt)
{
    target_angle += speed * dt;
}

void boost::AddOneBulletTarget()
{
    target_angle += ONE_BULLET_ANGLE;
}

void boost::SafetyCheck()
{
    if (!command_enable ||
        !IsReady() ||
        motor->GetWorkingState() == Motor::WorkingState::STOP)
    {
        enabled = false;
        return;
    }

    if (motor->GetOnlineStatus() == Motor::OnlineState::OFFLINE)
    {
        enabled = false;
        motor->SetEnable(false);
        return;
    }

    enabled = true;
}