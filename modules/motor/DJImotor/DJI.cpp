/**
 * @file dji_motor.cpp
 * @brief DJI 智能电机实现类
 */

#include "DJI.h"
#include "bsp_dwt.h"
#include <cstring>

#include "arm_math.h"
#include "basic_math.h"

namespace Motor {

/* --- 静态物理常量 --- */
static constexpr float ECD_2_ANGLE = 360.0f / 8192.0f;         ///< 编码器刻度转角度系数
static constexpr float ECD_2_RADS = 2.0f * 3.1415926f / 8192.0f; ///< 编码器刻度转弧度系数
static constexpr float ANGLE_2_ECD = 8192.0f / 360.0f;         ///< 角度转编码器刻度系数
static constexpr float RPM_2_APS = 360.0f / 60.0f;             ///< RPM 转 度/秒 系数
static constexpr float RPM_2_RADS = 2.0f * 3.1415926f / 60.0f; ///< RPM 转 弧度/秒 系数

/* ----------------------- DJIMotor 成员函数 ----------------------- */

DJIMotor::DJIMotor(const MotorInitConfig& config)
    : type_(config.motor_type),
      setting_(config.controller_setting),
      power_limit_status_(config.power_limit_mode)
{
    // 1. 初始化级联 PID 实例
    controller_.angle_PID.Init(config.angle_pid_config);
    controller_.speed_PID.Init(config.speed_pid_config);
    controller_.current_PID.Init(config.current_pid_config);

    // 2. 绑定反馈指针
    controller_.gyro_angle_feedback_ptr = config.gyro_angle_feedback_ptr;
    controller_.gyro_speed_feedback_ptr = config.gyro_speed_feedback_ptr;
    controller_.other_angle_feedback_ptr = config.other_angle_feedback_ptr;
    controller_.other_speed_feedback_ptr = config.other_speed_feedback_ptr;

    // 3. 根据电机型号确定物理量转换参数 (基于大疆官方手册)
    if (type_ == MotorType::M3508)
    {
        ECD_To_Current = 20.0f / 16384.0f;        // 20A / 16384
        Current_To_Out = 16384.0f / 20.0f;        // 16384 / 20A
        Encoder_Num_Per_Round = 8192;
        Theoretical_Output_Current_Max = 20.0f;   // M3508 的理论最大输出电流为20A
        Gear_Ratio = 19.0f;                       // M3508 的减速比为 19:1
    }
    else if (type_ == MotorType::GM6020)
    {
        ECD_To_Current = 3.0f / 16384.0f;         // 3A / 16384
        Current_To_Out = 16384.0f / 3.0f;
        Encoder_Num_Per_Round = 8192;             // GM6020 的编码器分辨率为8192
        Theoretical_Output_Current_Max = 3.0f;    // GM6020 的理论最大输出电流为3A
        Gear_Ratio = 1.0f;                        // GM6020 默认直驱(减速比1:1)
    }
    else if (type_ == MotorType::M2006)
    {
        ECD_To_Current = 10.0f / 10000.0f;        // 10A / 10000
        Current_To_Out = 10000.0f / 10.0f;
        Encoder_Num_Per_Round = 8192;
        Theoretical_Output_Current_Max = 10.0f;   // M2006 的理论最大输出电流为10A
        Gear_Ratio = 36.0f;                       // M2006 的减速比为 36:1
    }

    // 4. 在 FDCAN 管理器中注册硬件接口
    // 关键点：
    // - owner_id 保存当前对象指针，用于回调时反查 DJIMotor 实例；
    // - callback 统一绑定到静态中转函数，再由中转函数调用成员函数 Decode。
    // 这样可以保证每次收到该电机的 CAN 报文时，都能进入本对象的解析流程。
    bsp::FdcanConfig can_cfg = config.can_config;
    can_cfg.owner_id = this;
    can_cfg.callback = CanRxCallback;
    can_ins_ = bsp::FdcanManager::Instance().Register(can_cfg);

    // // 4.1 如果启用了功率限制功能，注册到功率限制器中
    // if (config.power_limit_mode == PowerLimitStatus::LIMITED)
    //     MotorPowerLimiter::Instance().registerMotor(this);

    // 5. 初始化守护进程（看门狗），超时时间设为 5 个周期 (若周期为10ms则为50ms)
    daemon_.Init(5, this, [](void* obj) {
        static_cast<DJIMotor*>(obj)->OnLost();
    });
}

void DJIMotor::Decode(bsp::FdcanInstance* instance)
{
    uint8_t* rxbuff = instance->rx_buff;

    // 解析角度原始值并映射至 0-2pi
    measure_.last_ecd = measure_.ecd;
    measure_.ecd = (static_cast<uint16_t>(rxbuff[0]) << 8) | rxbuff[1];
    measure_.angle_single_round = measure_.ecd * ECD_2_RADS;

    // 解析速度
    float raw_speed = static_cast<float>(static_cast<int16_t>(rxbuff[2] << 8 | rxbuff[3])) * RPM_2_RADS;
    measure_.speed_rads = raw_speed;
    measure_.shaft_speed_rads = raw_speed / Gear_Ratio;

    // 解析反馈电流
    measure_.current_raw = (rxbuff[4] << 8) | rxbuff[5];
    measure_.real_current = measure_.current_raw * ECD_To_Current;
    measure_.temperature = rxbuff[6];

    // 更新多圈计数
    UpdateMultiTurn();

    // 收到数据，喂狗并重置在线状态
    daemon_.Reload();
    if (online_status_ == OnlineState::OFFLINE)
        online_status_ = OnlineState::ONLINE;
}

void DJIMotor::CanRxCallback(bsp::FdcanInstance* instance)
{
    /**
     * @brief 从 BSP 回调上下文中恢复电机对象并转发到成员解析函数
     * @note
     * - `instance->id` 由构造阶段注册时写入 (`owner_id = this`)。
     * - 这里做空指针保护，避免异常场景导致非法访问。
     */
    if (instance == nullptr || instance->id == nullptr) {
        return;
    }

    static_cast<DJIMotor*>(instance->id)->Decode(instance);
}

void DJIMotor::UpdateMultiTurn() {
    // 处理上电瞬间的初始位置，防止出现巨大的跳变
    if (is_first_frame_) {
        is_first_frame_ = false;
        return;
    }

    // 判定跨越 0 点的情况：如果两次编码器变化超过半圈 (4096)，判定为跨越
    if (measure_.ecd - measure_.last_ecd > 4096) measure_.total_round--;
    else if (measure_.ecd - measure_.last_ecd < -4096) measure_.total_round++;

    // 计算连续的累计角度
    measure_.total_angle = static_cast<float>(measure_.total_round) * 2 * PI + measure_.angle_single_round;
}

void DJIMotor::ControlTick()
{
    // 若电机处于停止或者离线状态，不执行 PID，输出直接清零
    if (working_state_ == WorkingState::STOP || online_status_ == OnlineState::OFFLINE) {
        set_current_ = 0;
        return;
    }

    float ref = controller_.pid_ref;
    // 处理电机反转标志
    if (setting_.motor_reverse_flag == Direction::REVERSE) ref *= -1.0f;

    // --- 1. 位置环计算 ---
    if (setting_.close_loop_type_mask & static_cast<uint8_t>(LoopType::ANGLE_LOOP))
    {
        target_angle_ = ref;  // 记录当前位置环真实目标值 (用于调试或遥测)
        // 选择反馈来源（内置编码器或外部陀螺仪）
        float fdb = 0;
        if (setting_.angle_feedback_source == FeedbackSource::MOTOR_FEED)
            fdb = measure_.total_angle; // 直接使用电机的累计角度作为反馈
        if (setting_.angle_feedback_source == FeedbackSource::GYRO_FEED)
            fdb = *controller_.gyro_angle_feedback_ptr;
        else
            fdb = *controller_.other_angle_feedback_ptr;

        // 角度环前馈注入
        if (static_cast<bool>(setting_.feedforward_mask & FeedforwardType::ANGLE))
            ref += angle_feedforward;

        // 这里采用 MIT 模式或标准计算逻辑输出期望速度
        controller_.angle_PID.Set_Target(ref);
        controller_.angle_PID.Set_Measure(fdb);
        ref = controller_.angle_PID.calculate();
    }

    // --- 2. 速度环计算 ---
    if (setting_.close_loop_type_mask & static_cast<uint8_t>(LoopType::SPEED_LOOP))
    {
        target_speed_ = ref;  // 记录当前速度环真实目标值 (可能是外层直接下发，也可能是位置环的输出)

        float fdb = 0;
        if (setting_.speed_feedback_source == FeedbackSource::MOTOR_FEED)
            fdb = measure_.speed_rads;
        else if (setting_.speed_feedback_source == FeedbackSource::GYRO_FEED)
            fdb = *controller_.gyro_speed_feedback_ptr;
        else
            fdb = *controller_.other_speed_feedback_ptr;

        if (static_cast<bool>(setting_.feedforward_mask & FeedforwardType::SPEED))
            ref += speed_feedforward;

        controller_.speed_PID.Set_Target(ref);
        controller_.speed_PID.Set_Measure(fdb);
        ref = controller_.speed_PID.calculate();
    }

    // --- 3. 电流环计算 (通常由电调内部完成，此处为上位机级联) ---
    if (static_cast<bool>(setting_.feedforward_mask & FeedforwardType::CURRENT))
        ref += current_feedforward;

    if (setting_.close_loop_type_mask & static_cast<uint8_t>(LoopType::CURRENT_LOOP))
    {
        target_current_ = ref; // 记录当前电流环真实目标值

        controller_.current_PID.Set_Target(ref);
        controller_.current_PID.Set_Measure(static_cast<float>(measure_.current_raw));
        ref = controller_.current_PID.calculate();
    }


    // 处理反馈反向标志
    if (setting_.feedback_reverse_flag == Direction::REVERSE) ref *= -1.0f;
    // 限幅，超出理论最大输出电流也没有必要发出去了
    // Math_Constrain(&ref, -Theoretical_Output_Current_Max, Theoretical_Output_Current_Max);

    set_current_ = ref;

    // 计算下一时刻估计功率
    PowerEstimateCaculate();
}

void DJIMotor::OnLost()
{
    online_status_ = OnlineState::OFFLINE;
    set_current_ = 0;
}

/* ----------------------- DJIMotorManager 成员函数 ----------------------- */

DJIMotorManager::DJIMotorManager() {
    // 初始化 12 组发送 ID 槽位 (对应 3 条 CAN 线，每条线 4 个控制 ID)
    uint32_t base_ids[4] = {0x1fe, 0x1ff, 0x200, 0x2fe};
    FDCAN_HandleTypeDef* handles[3] = {&hfdcan1, &hfdcan2, &hfdcan3};

    for (int bus = 0; bus < 3; ++bus) {
        for (int grp = 0; grp < 4; ++grp) {
            uint8_t idx = bus * 4 + grp;
            sender_groups_[idx].can_bus = handles[bus];
            sender_groups_[idx].can_id = base_ids[grp];
            sender_groups_[idx].active = false;
        }
    }
}

DJIMotor* DJIMotorManager::Init(MotorInitConfig& config)
{
    // 1. 确定物理 ID (1-8)
    uint8_t dial_id = config.can_config.tx_id; // 约定输入为 1-8
    uint8_t motor_id = dial_id - 1;

    // 2. 自动计算反馈 RX_ID (对齐原版 C 逻辑)
    if (config.motor_type == MotorType::GM6020)
    {
        config.can_config.rx_id = 0x204 + dial_id; // 0x204 + 1..8
    }
    else
    {
        config.can_config.rx_id = 0x200 + dial_id; // 0x200 + 1..8
    }

    // 3. ID 冲突检查
    for (auto m : motors_)
    {
        if (m->can_ins_->can_handle == config.can_config.can_handle &&
            m->can_ins_->rx_id == config.can_config.rx_id)
        {
            // 发现冲突，进入死循环或抛出错误
            while(1);
        }
    }

    // 4. 计算发送分组 (Sender Grouping)
    uint8_t bus_offset = 0;
    if (config.can_config.can_handle == &hfdcan1)
    {
        bus_offset = 0;
    }
    else if (config.can_config.can_handle == &hfdcan2)
    {
        bus_offset = 4;
    }
    else if (config.can_config.can_handle == &hfdcan3)
    {
        bus_offset = 8;
    }

    uint8_t sender_group;
    uint8_t message_idx;

    if (config.motor_type == MotorType::GM6020)
    {
        // 6020: ID 1-4 -> 0x1fe (Grp 0), ID 5-8 -> 0x2fe (Grp 3)
        sender_group = (motor_id < 4) ? bus_offset + 0 : bus_offset + 3;
        message_idx = motor_id % 4;
    }
    else
    {
        // 3508/2006: ID 1-4 -> 0x200 (Grp 2), ID 5-8 -> 0x1ff (Grp 1)
        sender_group = (motor_id < 4) ? bus_offset + 2 : bus_offset + 1;
        message_idx = motor_id % 4;
    }

    // 5. 创建电机实例 (注意：构造函数现在不需要重复计算这些)
    DJIMotor* motor = new DJIMotor(config);
    motor->sender_group_ = sender_group;
    motor->message_idx_ = message_idx;

    sender_groups_[sender_group].active = true;
    motors_.push_back(motor);

    return motor;
}

void DJIMotorManager::ControlAll() {
    // 遍历执行所有电机的控制环
    for (auto motor : motors_) {
        motor->ControlTick();
    }
}

void DJIMotorManager::TransmitAll() {
    // 1. 重置所有激活状态的发送缓冲区
    for (auto& grp : sender_groups_)
    {
        if (grp.active) std::memset(grp.tx_buff, 0, 8);
    }

    // // 发送之前还需要进行功率控制的逻辑
    // MotorPowerLimiter::Instance().run();

    // 2. 填充各电机的电流计算结果到对应的缓冲区偏移位置
    for (auto motor : motors_)
    {
        if (motor->working_state_ == WorkingState::ENABLED && motor->online_status_ == OnlineState::ONLINE)
        {
            // Math_Constrain(&motor->set_current_, -motor->Theoretical_Output_Current_Max, motor->Theoretical_Output_Current_Max);
            float temp_out = (motor->set_current_) * motor->Current_To_Out;
            // 将电流值转换为电调期望的整数格式
            auto out = static_cast<int16_t>(temp_out);
            uint8_t* buff = sender_groups_[motor->sender_group_].tx_buff;

            // 大疆协议：高位在前 (Big-Endian)
            buff[motor->message_idx_ * 2] = static_cast<uint8_t>((out >> 8) & 0xFF);
            buff[motor->message_idx_ * 2 + 1] = static_cast<uint8_t>(out & 0xFF);
        }
    }

    // 3. 调用底层驱动统一发送
    for (auto& grp : sender_groups_)
    {
        if (grp.active)
        {
            canx_send_data(grp.can_bus, grp.can_id, grp.tx_buff, 8);
        }
    }
}

} // namespace Motor
