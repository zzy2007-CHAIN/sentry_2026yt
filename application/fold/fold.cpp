//
// Created by LENOVO on 2026/11/15.
//

#include "fold.h"
#include "i6x_control.hpp"
#include "Xyaw.h"

namespace
{
    // 角度转弧度的换算系数：1° = PI / 180 rad。
    constexpr float DEG_TO_RAD = PI / 180.0f;
    // 升起完成后，两个 pitch 关节的目标角度（90°）。
    constexpr float PITCH_UP_ANGLE = 90.0f * DEG_TO_RAD;

    constexpr float ANGLE_TOLERANCE = 2.0f * DEG_TO_RAD;  // 到位允许的角度误差 ±2°
    constexpr float SPEED_TOLERANCE = 3.0f * DEG_TO_RAD;  // 到位允许的速度误差 ±3°/s

    // 连续满足到位条件 100 ms，才进入下一步。
    constexpr uint32_t SETTLE_TIME_MS = 100U;

    // 每个动作阶段最长允许时间，按实物调整。
    constexpr uint32_t STAGE_TIMEOUT_MS = 10000U;

    // IMU 采样超过 20 ms 没有刷新，就认为反馈失效。
    constexpr uint32_t IMU_TIMEOUT_MS = 20U;

    constexpr float IMU_PITCH_DIRECTION = 1.0f;

    constexpr float DPITCH_COUPLING_DIRECTION = 1.0f;

    /**
     * @brief 判断某个轴是否已在目标角度附近并基本停稳
     * @param angle  当前角度，单位 rad
     * @param target 目标角度，单位 rad
     * @param speed  当前角速度，单位 rad/s
     * @return 角度与速度同时落在允差内时返回 true
     */
    bool Near(float angle, float target, float speed)
    {
        // 先排除 NaN / Inf，避免无效反馈被误判成已到位。
        return std::isfinite(angle) &&
               std::isfinite(speed) &&
               // 角度误差在 ±2° 以内。
               std::fabs(angle - target) <= ANGLE_TOLERANCE &&
               // 速度接近 0，认为机构已经停稳。
               std::fabs(speed) <= SPEED_TOLERANCE;
    }
}

void fold::Init()
{
    // 单例只初始化一次，重复调用直接返回。
    if (initialized)
        return;

    // 依次初始化三个关节的驱动与通信。
    Xyaw::Instance().Init();
    Dpicth::Instance().Init();
    Xpicth::Instance().Init();

    // 未标零前保持失能，防止上电就输出力矩。
    Xyaw::Instance().SetEnable(false);
    Dpicth::Instance().SetEnable(false);
    Xpicth::Instance().SetEnable(false);

    initialized = true;  // 标记初始化完成
}

/**
 * @brief 将末端 IMU 姿态换算成 Xpicth 关节反馈
 *
 * 机械上 Xpicth 与 Dpicth 的转角叠加后才等于 IMU 看到的总 pitch，
 * 所以这里先按安装方向归一，再减掉 Dpicth 带动的那一部分。
 */
void fold::UpdatePitchFeedback(
    const modules::InertialSystem::Attitude& imu)
{
    auto& dpitch = Dpicth::Instance();  // 大 pitch 关节
    auto& xpitch = Xpicth::Instance();  // 小 pitch 关节

    const uint32_t now = HAL_GetTick();  // 当前毫秒时基

    // 反馈有效的三个前提：数据可用、没有超时、三个数值都是有限值。
    imu_feedback_valid =
        imu.valid &&
        now - imu.sample_tick <= IMU_TIMEOUT_MS &&
        std::isfinite(imu.roll_rad) &&
        std::isfinite(imu.pitch_rad) &&
        std::isfinite(imu.gyro_rad[1]);

    if (imu_feedback_valid)
    {
        /*
         * 对绕 IMU Y 轴转动的平面机构：
         *
         * sin(total_pitch) = sin(Euler pitch)
         * cos(total_pitch) = cos(Euler roll) * cos(Euler pitch)
         *
         * 使用 atan2 得到完整平面转角。
         * 避免直接使用 Euler pitch 时在 90°附近折返。
         */
        const float sin_pitch = std::sin(imu.pitch_rad);  // 平面转角的 sin 分量
        const float cos_pitch =
            std::cos(imu.roll_rad) * std::cos(imu.pitch_rad);  // 平面转角的 cos 分量

        // 投影过小时无法可靠计算平面转角。
        imu_feedback_valid =
            sin_pitch * sin_pitch + cos_pitch * cos_pitch > 0.25f;

        if (imu_feedback_valid)
        {
            // 求单圈平面角，并用方向系数统一成“升起为正”。
            const float single_angle =
                IMU_PITCH_DIRECTION *
                std::atan2(sin_pitch, cos_pitch);

            // 首帧只记录初值；之后累加增量，跨过 ±180° 也不会跳变。
            if (!imu_angle_initialized)
            {
                total_imu_angle = single_angle;
                imu_angle_initialized = true;
            }
            else
            {
                // remainder 取最短角差，保证总角度连续。
                total_imu_angle += std::remainder(
                    single_angle - last_imu_angle,
                    2.0f * PI);
            }

            last_imu_angle = single_angle;  // 保存本帧单圈角，供下周期求差

            /*
             * 关节自身角度 = 末端总角度 - Dpicth 带动的角度
             * 关节自身速度 = 末端总速度 - Dpicth 带动的速度
             *
             * Xpicth::SetCurrentAsZero() 会记录此反馈的初始偏置。
             */
            const float joint_angle =
                total_imu_angle -
                DPITCH_COUPLING_DIRECTION *
                dpitch.GetRelativeAngle();

            const float joint_speed =
                IMU_PITCH_DIRECTION * imu.gyro_rad[1] -
                DPITCH_COUPLING_DIRECTION *
                dpitch.GetRealSpeed();

            // 解算结果仍需是有限值，否则按反馈失效处理。
            imu_feedback_valid =
                std::isfinite(joint_angle) &&
                std::isfinite(joint_speed);

            if (imu_feedback_valid)
            {
                // xpitch.SetImuPitch(joint_angle, joint_speed);  // 交给 Xpicth 做闭环
                return;
            }
        }
    }

    // 通知 Xpicth 当前外部反馈无效。
    const float invalid =
        std::numeric_limits<float>::quiet_NaN();

    // xpitch.SetImuPitch(invalid, invalid);

    // 标零前若反馈中断，下次从有效姿态重新建立历史。
    if (!calibrated)
        imu_angle_initialized = false;
}

/**
 * @brief 首次连接后，等待有效、静止反馈再标零
 *
 * 任一条件不满足都返回 false，下个控制周期继续尝试。
 */
bool fold::CalibrateZero()
{
    auto& yaw = Xyaw::Instance();       // 小 yaw 关节
    auto& dpitch = Dpicth::Instance();  // 大 pitch 关节
    auto& xpitch = Xpicth::Instance();  // 小 pitch 关节

    // 反馈或任何一个驱动不在线，都不能标零。
    if (!imu_feedback_valid ||
        !yaw.IsOnline() ||
        !dpitch.IsOnline() ||
        !xpitch.IsOnline())
    {
        return false;
    }

    // 电机状态异常（堵转、故障等）时不允许标零。
    if (yaw.GetMotorState() >= 0x08U ||
        dpitch.GetMotorState() != 0U ||
        xpitch.GetMotorState() >= 0x08U)
    {
        return false;
    }

    // 标零时三个关节均应静止。
    if (!Near(0.0f, 0.0f, yaw.GetRealSpeed()) ||
        !Near(0.0f, 0.0f, dpitch.GetRealSpeed()) ||
        !Near(0.0f, 0.0f, xpitch.GetRealSpeed()))
    {
        return false;
    }

    // 标零过程保持失能，避免手动摆位时电机出力。
    yaw.SetEnable(false);
    dpitch.SetEnable(false);
    xpitch.SetEnable(false);

    // 分别调用，避免短路运算跳过后面的标零。
    yaw.Update();
    const bool yaw_ok = yaw.IsReady();
    const bool dpitch_ok = dpitch.SetCurrentAsZero();
    const bool xpitch_ok = xpitch.SetCurrentAsZero();

    // 任一轴标零失败，整体进入故障停止。
    if (!yaw_ok || !dpitch_ok || !xpitch_ok)
    {
        Stop();
        return false;
    }

    calibrated = true;  // 标零完成，之后失联也不再重标

    // 标零后目标全部归零，状态切到已折叠。
    yaw_target = 0.0f;
    dpitch_target = 0.0f;
    xpitch_target = 0.0f;

    ChangeState(State::FOLDED);
    return true;
}

/**
 * @brief 三个关节与 IMU 反馈是否全部可用
 */
bool fold::AllReady() const
{
    return imu_feedback_valid &&
           Xyaw::Instance().IsReady() &&      // yaw 驱动就绪
           Dpicth::Instance().IsReady() &&    // 大 pitch 驱动就绪
           Xpicth::Instance().IsReady() &&    // 小 pitch 驱动就绪
           Xyaw::Instance().GetMotorState() < 0x08U &&  // yaw 电机无故障
           Dpicth::Instance().GetMotorState() == 0U &&  // 大 pitch 电机正常
           Xpicth::Instance().GetMotorState() < 0x08U;   // 小 pitch 电机正常
}

/**
 * @brief 三个轴是否都在各自目标位附近
 */
bool fold::AtTargets() const
{
    return Near(
               Xyaw::Instance().GetRelativeAngle(),
               yaw_target,
               Xyaw::Instance().GetRealSpeed()) &&  // yaw 到位
           Near(
               Dpicth::Instance().GetRelativeAngle(),
               dpitch_target,
               Dpicth::Instance().GetRealSpeed()) &&  // 大 pitch 到位
           Near(
               Xpicth::Instance().GetRelativeAngle(),
               xpitch_target,
               Xpicth::Instance().GetRealSpeed());  // 小 pitch 到位
}

/**
 * @brief 三个轴是否已连续稳定在目标位
 * @param now 本周期时基，单位 ms
 */
bool fold::Reached(uint32_t now)
{
    // 任一轴没到位，稳定计时作废。
    if (!AtTargets())
    {
        settling = false;
        return false;
    }

    // 第一次满足到位条件，记录计时起点。
    if (!settling)
    {
        stable_start_tick = now;
        settling = true;
    }

    // 连续稳定满 100 ms 才算真正到位。
    return now - stable_start_tick >= SETTLE_TIME_MS;
}

void fold::ChangeState(State next)
{
    state = next;                       // 切换到新状态
    stage_start_tick = HAL_GetTick();  // 重新开始阶段超时计时
    settling = false;                  // 到位稳定计时清零
}

/**
 * @brief 升起：双 pitch 同时给 90°目标，小 yaw 保持
 */
bool fold::Rise()
{
    // 只有在遥控在线、已折叠且各轴就绪时才接受升起请求。
    if (!remote_connected ||
        state != State::FOLDED ||
        !AllReady())
    {
        return false;
    }

    yaw_target = Xyaw::Instance().GetRelativeAngle();  // yaw 保持当前角度不动

    dpitch_target = PITCH_UP_ANGLE;  // 大 pitch 目标 90°
    xpitch_target = PITCH_UP_ANGLE;  // 小 pitch 目标 90°

    ChangeState(State::RISING);
    return true;
}

/**
 * @brief 折叠：先请求小 yaw 回零
 */
bool fold::FoldDown()
{
    // 只有在遥控在线、已升起且各轴就绪时才接受折叠请求。
    if (!remote_connected ||
        state != State::RAISED ||
        !AllReady())
    {
        return false;
    }
    yaw_target = 0.0f;  // 第一步先把 yaw 转回零位
    // 两个 pitch 暂时保持升起目标。
    dpitch_target = PITCH_UP_ANGLE;
    xpitch_target = PITCH_UP_ANGLE;

    ChangeState(State::YAW_HOME);
    return true;
}

void fold::Stop()
{
    // 三个轴立即失能，切断力矩输出。
    Xyaw::Instance().SetEnable(false);
    Dpicth::Instance().SetEnable(false);
    Xpicth::Instance().SetEnable(false);

    ChangeState(State::FAULT);  // 记录故障状态，等待重新上电
}

void fold::SendControl()
{
    // 统一下发三个轴的控制量，外部不要重复调用。
    Xyaw::Instance().RunControl();
    Dpicth::Instance().RunControl();
    Xpicth::Instance().RunControl();
}

/**
 * @brief 非阻塞固定周期控制
 */
void fold::RunControl(
    bool remote_online,
    const modules::InertialSystem::Attitude& imu)
{
    Init();  // 首次调用时完成驱动初始化

    auto& yaw = Xyaw::Instance();       // 小 yaw 关节
    auto& dpitch = Dpicth::Instance();  // 大 pitch 关节
    auto& xpitch = Xpicth::Instance();  // 小 pitch 关节

    remote_connected = remote_online;  // 记录本周期的遥控在线状态

    // 先刷新 Dpicth，再用同周期反馈计算 Xpicth 关节角度。
    yaw.Update();
    dpitch.Update();
    UpdatePitchFeedback(imu);
    xpitch.Update();

    // 遥控失联：三个轴立即失能并停止动作计时。
    if (!remote_connected)
    {
        yaw.SetEnable(false);
        dpitch.SetEnable(false);
        xpitch.SetEnable(false);

        // 已经标零后发生失联，锁定停止，重连不会重新标零。
        // 急停期间停止输出并暂停动作计时；恢复后继续响应 B 拨杆。
        settling = false;
        stage_start_tick = HAL_GetTick();

        SendControl();
        return;
    }

    // 上电后先等待标零，期间不输出力矩。
    if (state == State::WAIT_ZERO)
        CalibrateZero();

    // 未标零或已故障：保持失能，直接返回。
    if (!calibrated || state == State::FAULT)
    {
        yaw.SetEnable(false);
        dpitch.SetEnable(false);
        xpitch.SetEnable(false);

        SendControl();
        return;
    }

    // 任一轴掉线或报故障，整体停机。
    if (!AllReady())
    {
        Stop();
        SendControl();
        return;
    }

    const uint32_t now = HAL_GetTick();  // 本周期时基

    // 这些状态属于“正在运动”，需要做超时保护。
    const bool moving =
        state == State::RISING ||
        state == State::YAW_HOME ||
        state == State::XPITCH_HOME ||
        state == State::DPITCH_HOME;

    // 阶段超时说明机构被卡住或反馈异常，直接停机。
    if (moving && now - stage_start_tick >= STAGE_TIMEOUT_MS)
    {
        Stop();
        SendControl();
        return;
    }

    // 动作阶段到位后，推进状态机。
    if (moving && Reached(now))
    {
        switch (state)
        {
            case State::RISING:
                ChangeState(State::RAISED);
                break;

            case State::YAW_HOME:
                // yaw 已回零，两 pitch 原位置保持完成。
                xpitch_target = 0.0f;
                ChangeState(State::XPITCH_HOME);
                break;

            case State::XPITCH_HOME:
                // 小 pitch 已折回，再允许大 pitch 折回。
                dpitch_target = 0.0f;
                ChangeState(State::DPITCH_HOME);
                break;

            case State::DPITCH_HOME:
                ChangeState(State::FOLDED);
                break;

            default:
                break;
        }
    }

    // 已升起后，按摇杆增量微调 pitch 与 yaw。
    if (state == State::RAISED)
    {
        // 小 pitch 目标累加，并限制在 0 ~ 90° 之间。
        xpitch_target = std::clamp(
            xpitch_target + pitch_step, 0.0f, PITCH_UP_ANGLE);

        // yaw 目标累加，并限制在机械限位内。
        yaw_target = std::clamp(
            yaw_target + yaw_step,
            yaw.GetMinAngle(), yaw.GetMaxAngle());
    }

    // 先使能，再设置目标，避免 Xpicth 首次使能清除目标。
    yaw.SetEnable(true);
    dpitch.SetEnable(true);
    xpitch.SetEnable(true);

    yaw.SetTargetAngle(yaw_target);        // 下发 yaw 目标
    dpitch.SetTargetAngle(dpitch_target);  // 下发大 pitch 目标
    xpitch.SetTargetAngle(xpitch_target);  // 下发小 pitch 目标

    // 发送之前统一检查三个轴的实际输出许可。
    yaw.Update();
    dpitch.Update();
    xpitch.Update();
    // 任一轴未获准出力，说明保护逻辑已介入，整体停机。
    if (!yaw.IsEnabled() ||
        !dpitch.IsEnabled() ||
        !xpitch.IsEnabled())
    {
        Stop();
    }
    SendControl();
}

void fold::UpdateI6xRemote(
    const FSi6XConfig::Output& rc,
    bool run,
    float dt,
    float xyaw_step)
{
    const auto& sw = rc.switch_position;

    if (run)
    {
        if (sw[FSi6XConfig::SWB] == I6xControl::kDown)
            Rise();
        else
            FoldDown();
    }

    const float pitch_step =
        run
            ? I6xControl::kPitchSign
                * I6xControl::Axis(rc.channel[FSi6XConfig::RIGHT_Y])
                * I6xControl::kPitchSpeed * dt
            : 0.0f;

    SetManualStep(pitch_step, run ? xyaw_step : 0.0f);
    RunControl(run, I6xControl::GetState().imu);
}

void FoldCommandTaskStep(
    const FSi6XConfig::Output& rc,
    bool run,
    bool fold_requested,
    float pitch_step_rad,
    float yaw_step_rad,
    bool paused)
{
    auto& dpitch = Dpicth::Instance();
    auto& xpitch = Xpicth::Instance();
    auto& xyaw = Xyaw::Instance();

    constexpr float DEG = PI / 180.0f;
    constexpr float PITCH_TARGET = -90.0f * DEG;
    constexpr float XPITCH_LOW_TARGET = -20.0f * DEG;  // B LOW 的 Xpicth 目标

    constexpr float YAW_HOME = Xyaw::XYAW_HOME_ENCODER_RAD;
    constexpr float YAW_FOLD = Xyaw::XYAW_FOLD_ENCODER_RAD;

    constexpr float ARRIVE_ERROR = 5.0f * DEG;
    constexpr float ZERO_SPEED_LIMIT = 0.20f;

    static bool pitch_calibrated = false;
    static bool startup_home_done = false;
    static bool waiting_for_b_up = true;

    static bool yaw_fold_started = false;
    static bool manual_ready = false;
    static bool returning = false;
    static bool yaw_home_done = false;

    static float dpitch_hold = 0.0f;
    static float xpitch_hold = 0.0f;

    dpitch.InitRobotControl();
    xpitch.InitRobotControl();
    xyaw.Init();

    const auto disable_outputs = [&]()
    {
        dpitch.SetEnable(false);
        xpitch.SetEnable(false);
        xyaw.SetEnable(false);

        dpitch.RunControl();
        xpitch.RunControl();
        xyaw.RunControl();
    };

    const auto reset_motion_state = [&]()
    {
        yaw_fold_started = false;
        manual_ready = false;
        returning = false;
        yaw_home_done = false;
    };

    const auto stop_all = [&]()
    {
        disable_outputs();
        startup_home_done = false;
        waiting_for_b_up = true;
        reset_motion_state();
    };

    if (!dpitch.IsRobotControlInitialized() ||
        !xpitch.IsRobotControlInitialized() ||
        !xyaw.IsInitialized())
    {
        stop_all();
        return;
    }

    if (!rc.is_online || !run)
    {
        stop_all();
        return;
    }

    if (paused)
    {
        disable_outputs();
        reset_motion_state();
        return;
    }

    // 刷新反馈，再判断目标和就绪状态。
    dpitch.Update();
    xpitch.Update();
    xyaw.Update();

    if (!xyaw.IsReady() ||
        xyaw.GetMotorState() >= 0x08U)
    {
        stop_all();
        return;
    }

    // Pitch 反馈失效后重新走原来的标零流程。
    if (pitch_calibrated &&
        (!dpitch.IsReady() || !xpitch.IsReady()))
    {
        pitch_calibrated = false;
    }

    const uint8_t b =
        rc.switch_position[FSi6XConfig::SWB];

    const bool b_up = b == I6xControl::kUp;
    const bool b_down =
        fold_requested && b == I6xControl::kDown;

    // 启动或重新连接后，Xyaw 先回固定编码器位置。
    // 等待 pitch 标零或等待 B 上位期间，也持续保持 HOME。
    if (!startup_home_done ||
        !pitch_calibrated ||
        waiting_for_b_up)
    {
        dpitch.SetEnable(false);
        xpitch.SetEnable(false);

        dpitch.RunControl();
        xpitch.RunControl();

        xyaw.SetTargetAngle(YAW_HOME);
        xyaw.SetEnable(true);
        xyaw.RunControl();

        startup_home_done =
            xyaw.IsEnabled() &&
            std::fabs(xyaw.GetRelativeAngle() - YAW_HOME)
                <= ARRIVE_ERROR &&
            std::fabs(xyaw.GetRealSpeed())
                < ZERO_SPEED_LIMIT;

        if (!startup_home_done)
            return;

        // 延续原逻辑：折叠动作开始前，B 必须先回上位。
        if (!b_up)
            return;

        if (!pitch_calibrated)
        {
            const bool can_zero =
                dpitch.IsOnline() &&
                xpitch.IsOnline() &&
                dpitch.GetMotorState() == 0U &&
                xpitch.GetMotorState() < 0x08U &&
                std::isfinite(dpitch.GetRealSpeed()) &&
                std::isfinite(xpitch.GetRealSpeed()) &&
                std::fabs(dpitch.GetRealSpeed())
                    < ZERO_SPEED_LIMIT &&
                std::fabs(xpitch.GetRealSpeed())
                    < ZERO_SPEED_LIMIT;

            if (!can_zero)
                return;

            const bool dpitch_zero_ok =
                dpitch.SetCurrentAsZero();

            const bool xpitch_zero_ok =
                xpitch.SetCurrentAsZero();

            pitch_calibrated =
                dpitch_zero_ok &&
                xpitch_zero_ok &&
                dpitch.IsReady() &&
                xpitch.IsReady();

            if (!pitch_calibrated)
                return;
        }

        waiting_for_b_up = false;
        return;
    }

    if ((!b_up && !b_down) ||
        !dpitch.IsReady() ||
        !xpitch.IsReady() ||
        dpitch.GetMotorState() != 0U ||
        xpitch.GetMotorState() >= 0x08U)
    {
        stop_all();
        return;
    }

    float dpitch_target = 0.0f;
    float xpitch_target = 0.0f;
    float xyaw_target = YAW_HOME;

    if (b_down)
    {
        returning = false;
        yaw_home_done = false;

        dpitch_target = PITCH_TARGET;
        xpitch_target = PITCH_TARGET;

        // 折叠完成后，保留原来的手动调节入口。
        if (manual_ready)
        {
            xpitch_target = xpitch.GetTargetAngle();

            if (std::isfinite(pitch_step_rad))
                xpitch_target += pitch_step_rad;
        }

        if (!yaw_fold_started)
        {
            const bool dpitch_arrived =
                std::fabs(
                    dpitch.GetRelativeAngle() - dpitch_target)
                <= ARRIVE_ERROR;

            const bool xpitch_arrived =
                std::fabs(
                    xpitch.GetRelativeAngle() - xpitch_target)
                <= ARRIVE_ERROR;

            if (dpitch_arrived && xpitch_arrived)
                yaw_fold_started = true;
        }

        // Pitch 到位后，Xyaw 才去折叠位置。
        xyaw_target =
            yaw_fold_started ? YAW_FOLD : YAW_HOME;

        if (manual_ready)
        {
            xyaw_target = xyaw.GetTargetAngle();

            if (std::isfinite(yaw_step_rad))
                xyaw_target += yaw_step_rad;
        }
    }
    else
    {
        manual_ready = false;

        if (!returning)
        {
            returning = true;
            yaw_home_done = false;
            yaw_fold_started = false;

            dpitch_hold = dpitch.GetRelativeAngle();
            xpitch_hold = xpitch.GetRelativeAngle();
        }

        xyaw_target = YAW_HOME;

        if (!yaw_home_done &&
            xyaw.IsEnabled() &&
            std::fabs(xyaw.GetRelativeAngle() - YAW_HOME) <= ARRIVE_ERROR &&
            std::fabs(xyaw.GetRealSpeed()) < ZERO_SPEED_LIMIT)
        {
            yaw_home_done = true;
        }

        // Xyaw 回位期间，两轴保持各自进入 LOW 时的位置。
        dpitch_target = yaw_home_done ? 0.0f : dpitch_hold;
        xpitch_target = yaw_home_done ? XPITCH_LOW_TARGET : xpitch_hold;
    }

    // 先请求使能，再写入本周期目标。
    dpitch.SetEnable(true);
    xpitch.SetEnable(true);
    xyaw.SetEnable(true);

    dpitch.SetTargetAngle(dpitch_target);
    xpitch.SetTargetAngle(xpitch_target);
    xyaw.SetTargetAngle(xyaw_target);

    dpitch.RunControl();
    xpitch.RunControl();
    xyaw.RunControl();

    if (!dpitch.IsEnabled() ||
        !xpitch.IsEnabled() ||
        !xyaw.IsEnabled())
    {
        stop_all();
        return;
    }

    if (b_down &&
        !manual_ready &&
        yaw_fold_started &&
        std::fabs(dpitch.GetRelativeAngle() - PITCH_TARGET)<= ARRIVE_ERROR &&
        std::fabs(xpitch.GetRelativeAngle() - PITCH_TARGET)<= ARRIVE_ERROR &&
        std::fabs(xyaw.GetRelativeAngle() - YAW_FOLD)<= ARRIVE_ERROR &&
        std::fabs(xyaw.GetRealSpeed())< ZERO_SPEED_LIMIT)
    {
        manual_ready = true;
    }
}

void FoldI6xRemoteTaskStep(bool allow_motion)
{
    // 原任务入口复用同一折叠执行流程。
    using namespace FSi6XConfig;
    const auto& input = I6xControl::GetState();
    const auto& sw = input.rc.switch_position;
    static bool fold_requested = false;

    if (!allow_motion)
    {
        if (!input.run)
            fold_requested = false;

        FoldCommandTaskStep(input.rc, input.run, fold_requested,
                            0.0f, 0.0f, true);
        return;
    }

    if (!input.run || sw[SWB] == SWITCH_LOW) fold_requested = false;
    if (input.run && sw[SWB] == SWITCH_HIGH && sw[SWC] == SWITCH_LOW ) fold_requested = true;
    const bool manual = fold_requested && sw[SWA] == SWITCH_LOW &&
        sw[SWB] == SWITCH_HIGH && sw[SWD] == SWITCH_LOW;
    const float stick = I6xControl::Axis(input.rc.channel[RIGHT_Y]);
    const float xpitch_step = manual && sw[SWC] == SWITCH_LOW
        ? I6xControl::kPitchSign * stick * I6xControl::kPitchSpeed * input.dt : 0.0f;
    const float xyaw_step = manual && sw[SWC] == SWITCH_MID
        ? I6xControl::kXyawSign * stick * I6xControl::kXyawSpeed * input.dt : 0.0f;
    FoldCommandTaskStep(input.rc, input.run, fold_requested, xpitch_step, xyaw_step,false);
}

