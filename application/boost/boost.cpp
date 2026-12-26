/**
 * @file boost.cpp
 * @brief 2006 拨弹盘控制模块实现。
 *
 * 使用 DJIMotor 的 M2006 电机对象，以连续目标角度或目标速度驱动拨弹盘：
 * 单发和反转使用角度环，连发通常直接使用速度环；堵转回退期间切回角度环。
 * RunControl() 完成一个控制周期并统一发送 DJI 电机 CAN 报文。
 */
#include "boost.h"
#include "fdcan.h"

#include <cmath>

/**
 * @brief 注册 M2006 拨弹盘电机并配置角度/速度双环。
 * @details 角度环和速度环的反馈源都绑定到 data 缓存，由 UpdateMeasure() 每周期
 *          刷新。函数可重复调用；只有电机注册成功后才会置 initialized 为 true。
 */
void boost::Init()
{
    if (initialized)
        return;

    auto& manager = Motor::DJIMotorManager::Instance();

    Motor::MotorInitConfig config{};

    config.motor_type = Motor::MotorType::M2006;

    /*
     * 电机底层同时具备角度环和速度环。
     *
     * 单发、反转及堵转回退：
     *   由角度环接收连续目标角度，输出目标速度，再由速度环输出电流。
     *
     * 连发：
     *   通常关闭角度环，直接以速度环跟踪目标转速，速度环输出电流。
     */
    config.controller_setting = {
        .outer_loop_type = Motor::LoopType::ANGLE_LOOP,

        .close_loop_type_mask =
            static_cast<uint8_t>(Motor::LoopType::ANGLE_LOOP) |
            static_cast<uint8_t>(Motor::LoopType::SPEED_LOOP),

        .feedforward_mask = Motor::FeedforwardType::NONE,
        .motor_reverse_flag = Motor::Direction::NORMAL,
        .feedback_reverse_flag = Motor::Direction::NORMAL,

        // 两个反馈都取自 data 中的缓存，保证与上层看到的数据一致。
        .angle_feedback_source = Motor::FeedbackSource::OTHER_FEED,
        .speed_feedback_source = Motor::FeedbackSource::OTHER_FEED,
    };

    // 角度外环使用 P 控制，输出限幅为最大目标速度。
    config.angle_pid_config = {
        .kp = 25.0f,
        .ki = 0.0f,
        .kd = 0.0f,
        .max_out = ANGLE_MAX_SPEED,
    };

    // 速度内环使用 P 控制，输出限幅为最大允许电流。
    config.speed_pid_config = {
        .kp = 0.55f,
        .ki = 2.0f,
        .kd = 0.0f,
        .max_out = SPEED_MAX_CURRENT,
    };

    // 电流环由电机电调内部完成，MCU 不额外配置。
    config.current_pid_config = {};

    // 角度/速度反馈指针指向本类维护的测量缓存。
    config.other_angle_feedback_ptr = &data.angle;
    config.other_speed_feedback_ptr = &data.speed;

    config.can_config = {
        .mode = bsp::FdcanMode::Classic_mod,
        .can_handle = &hfdcan1,

        // 拨弹盘电调拨码 ID，需与硬件保持一致；管理器支持 1~8。
        .tx_id = 3,
        .rx_id = 0,
        .callback = nullptr,
        .owner_id = nullptr,
    };

    config.power_limit_mode = Motor::PowerLimitStatus::NORMAL;

    motor = manager.Init(config);

    if (motor == nullptr)
        return;

    // 初始化完成后先禁止输出，并复位内部状态和目标角度。
    motor->SetRef(0.0f);
    motor->SetEnable(false);

    initialized = true;
    enabled = false;
    command_enable = false;
    target_angle = 0.0f;
    data.state = Booster_2006::State::NORMAL;
}

/**
 * @brief 执行一个控制周期并发送所有 DJI 电机的 CAN 报文。
 * @param dt 控制周期，单位 s。
 * @details 先调用 Update() 完成反馈、目标与堵转状态更新，再执行本电机的
 *          ControlTick()，最后统一调用 TransmitAll()。
 */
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

/**
 * @brief 保存上层下发的发射控制命令。
 * @param new_command 最新发射命令。
 * @note 本函数只缓存命令，实际模式处理在下一个控制周期的 Update() 中进行。
 */
void boost::SetCommand(const Shoot_Ctrl_Cmd_s& new_command)
{
    command = new_command;
}

/**
 * @brief 允许或禁止拨弹盘响应发射命令。
 * @param enable true 允许响应命令；false 立即停止输出并复位状态。
 * @details 从未允许切换到允许时，以当前位置作为目标基准，避免追赶旧目标；
 *          同时清空模式记录，保证单发按新的模式边沿触发。
 */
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
        // 关闭时撤销内部使能、对齐目标并复位堵转状态机。
        enabled = false;
        target_angle = data.angle;
        data.target_angle = target_angle;
        data.state = Booster_2006::State::NORMAL;
        jam_time = 0.0f;
        process_time = 0.0f;
        last_load_mode = LOAD_STOP;


        if (motor != nullptr)
        {
            // 目标对齐当前位置后再关闭输出，避免重新使能时追赶旧位置。
            motor->SetRef(target_angle);
            motor->SetEnable(false);
        }
    }
}

/**
 * @brief 查询初始化状态和电机在线状态。
 * @return true 表示初始化成功、电机对象有效且 DJIMotor 报告在线。
 */
bool boost::IsOnline() const
{
    return initialized &&
           motor != nullptr &&
           motor->GetOnlineStatus() == Motor::OnlineState::ONLINE;
}

/**
 * @brief 查询当前反馈是否有效。
 * @return true 表示电机在线且角度、速度、电流均为有限数值。
 */
bool boost::IsReady() const
{
    return IsOnline() &&
           std::isfinite(data.angle) &&
           std::isfinite(data.speed) &&
           std::isfinite(data.current);
}

/**
 * @brief 从电机对象读取反馈并刷新 data 缓存。
 * @details 电机离线时撤销内部使能并清除在线标志，但保留上一次数值供上层观察；
 *          在线时更新角度、速度和电流，供串级控制器及状态机使用。
 */
void boost::UpdateMeasure()
{
    if (!IsOnline())
    {
        // 反馈丢失时立即撤销输出许可，等待恢复后由命令重新使能。
        enabled = false;
        data.online = false;
        return;
    }

    const Motor::DJIMeasure& measure = motor->GetMeasure();

    // speed 是转子侧角速度，不是除以减速比后的输出轴速度。
    data.angle = measure.total_angle;
    data.speed = measure.speed_rads;
    data.current = measure.real_current;
    data.online = true;
}

/**
 * @brief 推进堵转检测与退弹处理状态机。
 * @param dt 控制周期，单位 s。
 * @details 运行状态下以电流绝对值超过 JAM_CURRENT_THRESHOLD 的持续时间判定
 *          堵转；确认后建立回退目标，在 PROCESS 阶段保持 JAM_PROCESS_TIME，
 *          随后回到 NORMAL。
 */
void boost::UpdateJamState(float dt)
{
    // 未使能时清除全部状态与计时，保证下次启动从正常状态开始。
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

        // 处理时间到达后退出堵转流程。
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
        // 堵转已判定，下一周期转入确认阶段建立回退目标。
        data.state = Booster_2006::State::CONFIRM;
        return;
    }

    /*
     * 正常状态下检测拨弹盘电流。
     */
    if (std::fabs(data.current) >= JAM_CURRENT_THRESHOLD)
    {
        // 使用绝对值兼容两个转动方向的电流符号。
        jam_time += dt;

        // 电流持续超限达到确认时间后置位堵转状态。
        if (jam_time >= JAM_CONFIRM_TIME)
        {
            jam_time = 0.0f;
            data.state = Booster_2006::State::JAM;
        }
    }
    else
    {
        // 电流回到阈值以下，立即清除计时并保持正常状态。
        jam_time = 0.0f;
        data.state = Booster_2006::State::NORMAL;
    }
}

/**
 * @brief 将目标角速度积分到目标角度。
 * @param speed 目标角速度，单位 rad/s，转子侧。
 * @param dt 积分时间，单位 s。
 */
void boost::SetTargetSpeed(float speed, float dt)
{
    target_angle += speed * dt;
}

/**
 * @brief 根据控制许可、反馈有效性和电机工作状态重新判定 enabled。
 * @note 当前 Update() 未调用本函数，实际保护由 Run() 和 Update() 完成；
 *       保留该接口供后续统一安全检查使用。
 */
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

/**
 * @brief 刷新反馈，校验命令并完成本周期目标计算和电机给定。
 * @param dt 控制周期，单位 s。
 * @details 执行顺序：
 *          1. 读取电机反馈；
 *          2. 计算连发目标角速度并调用 Run() 检查命令与周期；
 *          3. 检查失败则调用 SetEnable(false) 撤销输出；
 *          4. UpdateTarget() 处理模式切换和连续目标角度；
 *          5. UpdateJamState() 推进堵转状态机；
 *          6. ApplyMotorReference() 选择角度环或速度环并下发给定。
 * @note Run() 失败时 SetEnable(false) 会同时清除 command_enable，因此上层需在
 *       后续周期重新调用 SetEnable(true) 才允许再次启动。
 */
void boost::Update(float dt)
{
    if (!initialized || motor == nullptr) {
        return;
    }

    UpdateMeasure();

    // 当前命令模式和连发目标角速度：发频(发/s) × 每发角度(rad/发)。
    const auto mode = command.load_mode;
    const float speed_ref = mode == LOAD_BURSTFIRE
        ? command.shoot_rate * ONE_BULLET_ANGLE
        : 0.0f;

    // 命令、反馈或周期不满足条件时，关闭输出并清除本次运行状态。
    if (!Run(mode, dt, speed_ref)) {
        SetEnable(false);
        return;
    }

    // 处理模式切换并更新单发/反转使用的连续目标角度。
    UpdateTarget(mode, dt);

    // 先标记输出有效，堵转状态机才会按运行中的逻辑处理。
    enabled = true;
    const auto jam_state_before = data.state;
    UpdateJamState(dt);

    // 根据本周期模式及状态机结果，选择外环并写入电机给定。
    ApplyMotorReference(mode, speed_ref, jam_state_before);
}

/**
 * @brief 校验本周期是否允许拨弹盘输出。
 * @param mode 当前拨弹盘模式。
 * @param dt 控制周期，单位 s。
 * @param speed_ref 连发目标角速度，单位 rad/s。
 * @return true 表示命令、反馈、模式和周期均满足运行条件。
 * @details 仅连发、单发、反转属于可运行模式，LOAD_STOP 会被拒绝。连发还要求
 *          speed_ref 为有限正数；所有模式都要求 dt 为有限非负数。
 */
bool boost::Run(loader_mode_e mode, float dt, float speed_ref) const
{
    // 停止模式及未知模式不允许进入控制流程。
    const bool valid_mode =
        mode == LOAD_BURSTFIRE || mode == LOAD_1_BULLET ||
        mode == LOAD_REVERSE;

    // 连发直接使用速度环，必须给定有限且大于 0 的目标转速。
    const bool valid_speed =
        mode != LOAD_BURSTFIRE ||
        (std::isfinite(speed_ref) && speed_ref > 0.0f);

    return command_enable && IsReady() &&
           command.shoot_mode == SHOOT_ON && command.fire_enable &&
           valid_mode && valid_speed && std::isfinite(dt) && dt >= 0.0f;
}

/**
 * @brief 根据模式变化更新连续目标角度。
 * @param mode 当前拨弹盘模式。
 * @param dt 控制周期，单位 s。
 * @pre Run() 已保证 mode 为连发、单发或反转之一，且 dt 为非负有限值。
 * @details 模式切换时先把目标角度对齐当前位置，避免沿用上一模式的目标：
 *          - 切换到单发：在当前角度上增加 ONE_BULLET_ANGLE；
 *          - 切换到反转：从当前位置开始，每周期积分 BOOST_REVERSE_SPEED；
 *          - 切换到连发：角度目标仅在堵转回退时使用，因此同样先对齐当前位置。
 *          模式不变时只有一个周期性的动作：反转模式持续积分目标角度。
 */
void boost::UpdateTarget(loader_mode_e mode, float dt)
{
    if (mode != last_load_mode) {
        // 模式变化时丢弃旧目标，防止单发/反转沿用上一模式的位置。
        target_angle = data.angle;

        // 单发只在进入该模式的边沿增加一发，持续保持命令不会重复拨弹。
        if (mode == LOAD_1_BULLET) {
            target_angle += ONE_BULLET_ANGLE;
        }

        last_load_mode = mode;
    }

    // 反转每个周期都推进目标角度，进入反转的当周期也会立即积分一次。
    if (mode == LOAD_REVERSE) {
        SetTargetSpeed(BOOST_REVERSE_SPEED, dt);
    }
}

/**
 * @brief 根据拨弹盘模式和堵转阶段选择外环并写入最终电机给定。
 * @param mode 当前拨弹盘模式。
 * @param speed_ref 连发目标角速度，单位 rad/s。
 * @param jam_state_before 本周期状态机更新前的堵转状态。
 * @details 单发和反转始终使用角度环；连发默认关闭角度环、直接使用速度环。
 *          连发在堵转处理期间临时切回角度环，以执行状态机写入的回退目标；
 *          回退结束的当周期仍使用角度环，保证最后一次回退目标能下发。
 */
void boost::ApplyMotorReference(loader_mode_e mode, float speed_ref,
                               Booster_2006::State jam_state_before)
{
    using Booster_2006::State;

    // 状态机已进入回退流程，或本周期正在处理回退，则必须下发回退角度。
    // 回退结束的当周期仍应下发状态机刚写入的角度目标。
    const bool use_recovery_angle =
        jam_state_before == State::CONFIRM ||
        jam_state_before == State::PROCESS;
    // 单发/反转必须使用角度环；连发仅在回退期间使用角度环。
    const bool use_angle_loop =
        mode != LOAD_BURSTFIRE || use_recovery_angle;

    // 切换外环时底层会复位 PID，避免旧积分残留。
    motor->SetAngleLoopEnabled(use_angle_loop);

    if (use_angle_loop) {
        // 角度模式：给定连续目标角度，用于单发定位、反转和堵转回退。
        data.target_angle = target_angle;
        motor->SetRef(target_angle);
    } else {
        // 速度模式：没有角度目标，对外快照保持为实测角度。
        data.target_angle = data.angle;

        // 连发目标转速限幅后直接交给速度环。
        motor->SetRef(std::min(speed_ref, ANGLE_MAX_SPEED));
    }

    motor->SetEnable(true);
}
