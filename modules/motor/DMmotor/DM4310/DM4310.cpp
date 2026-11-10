/**
 * @file dm_motor.cpp
 * @brief 达妙（DM）电机驱动实现：MIT 协议编解码、级联 PID 控制与命令发送
 *
 * @details
 *   本文件是 dm_motor.h 中 DMMotor / DMMotorManager 的具体实现，核心内容包括：
 *     - MIT 协议物理量范围定义（位置/速度/力矩的量程与量化位数）；
 *     - 浮点数 <-> 无符号整数的线性量化/反量化；
 *     - 反馈帧解码（Decode）与多圈计数（UpdateMultiTurn）；
 *     - 级联 PID 控制计算（ControlTick）；
 *     - MIT 控制帧打包（PackMITCommand）与发送（Transmit）；
 *     - 特殊命令（使能/置零/清错/复位）发送；
 *     - 离线看门狗保护（OnLost）。
 *
 * @note
 *   MIT 协议的量程必须与电机驱动器固件保持一致；若驱动器固件修改了量程，
 *   本文件的 POSITION/Velocity/TORQUE 常量也必须同步修改，否则收发会错位。
 */
#include "DM4310.h"
#include <algorithm> // std::clamp
#include <cmath>     // PI 相关常量
#include <cstring>   // std::memset

namespace Motor {
namespace {

// ============================================================================
// MIT 协议的物理量范围，必须与电机驱动器协议保持一致。
// 若驱动器固件修改了量程，这里也必须同步修改，否则收发会错位。
// ============================================================================

// 圆周率常量，用于位置量程（-π ~ +π）以及多圈跨圈判断。
constexpr float PI = 12.5f;
// 位置范围：-π ~ +π，对应单圈机械角，16bit 量化。
// 16bit 可表示 0~65535，量程 2π 被均分为 65536 份，分辨率约 0.0000959 rad。
constexpr float POSITION_MIN = -PI;
constexpr float POSITION_MAX = PI;

// 速度范围：-30 ~ +30 rad/s，12bit 量化。
// 12bit 可表示 0~4095，量程 60 rad/s 被均分为 4096 份，分辨率约 0.01465 rad/s。
constexpr float VELOCITY_MIN = -30.0f;
constexpr float VELOCITY_MAX = 30.0f;

// 力矩范围：-10 ~ +10 N·m，12bit 量化。
// 12bit 可表示 0~4095，量程 20 N·m 被均分为 4096 份，分辨率约 0.004883 N·m。
constexpr float TORQUE_MIN = -10.0f;
constexpr float TORQUE_MAX = 10.0f;

} // namespace

/**
 * @brief 构造函数：初始化控制器、反馈指针、FDCAN 实例和通信超时保护
 *
 * 流程：
 *  1. 保存控制器配置和 MIT 参数
 *  2. 初始化三个 PID：角度环、速度环、电流/力矩环
 *  3. 绑定外部反馈指针和前馈指针
 *  4. 注册 FDCAN 实例，回调函数为 CanRxCallback
 *  5. 初始化看门狗，超时后调用 OnLost()
 *
 * @param config 电机初始化配置（含控制逻辑、三环 PID、CAN 硬件、MIT 参数等）
 */
DM4310Motor::DM4310Motor(const MotorInitConfig& config)
    : setting_(config.controller_setting), dm4310_params_(config.dm_params) {
    /* 初始化三环 PID：使用 config 中的 PID 配置分别初始化角度/速度/电流环 */
    controller_.angle_PID.Init(config.angle_pid_config);
    controller_.speed_PID.Init(config.speed_pid_config);
    controller_.current_PID.Init(config.current_pid_config);

    /* 绑定外部反馈源指针，可能为空，使用时需判空 */
    controller_.gyro_angle_feedback_ptr      = config.gyro_angle_feedback_ptr;   // 陀螺角度反馈
    controller_.gyro_speed_feedback_ptr      = config.gyro_speed_feedback_ptr;   // 陀螺速度反馈
    controller_.other_angle_feedback_ptr     = config.other_angle_feedback_ptr;  // 其他角度反馈
    controller_.other_speed_feedback_ptr     = config.other_speed_feedback_ptr;  // 其他速度反馈
    controller_.speed_feedforward_ptr        = config.speed_feedforward_ptr;     // 速度前馈
    controller_.current_feedforward_ptr      = config.current_feedforward_ptr;   // 电流前馈

    /* 注册 FDCAN 实例，回调指向本对象的 CanRxCallback */
    bsp::FdcanConfig can_config = config.can_config;
    can_config.owner_id = this;              // 把本对象指针存到 owner_id，回调时取回
    can_config.callback = CanRxCallback;     // 静态转发入口

    /* 取 CAN 发送 ID 的低 8 位作为电机 ID，用于协议校验 */
    // 达妙电机的反馈帧 D[0] 低 4 位为电机 ID，这里约定用发送 ID 低 8 位
    // 作为本地电机 ID（实际校验时只取低 4 位，见 Decode）。
    motor_id_ = static_cast<uint8_t>(can_config.tx_id & 0xFFU);

    /* 注册到 FDCAN 管理器，拿到实例句柄 */
    // 后续所有收发都通过 can_ins_ 完成。
    can_ins_ = bsp::FdcanManager::Instance().Register(can_config);

    /* 初始化看门狗：10 个 tick 未收到反馈就认为掉线 */
    // reload_count = 10，Daemon 管理器每个 tick 递减一次；超时后回调 OnLost()。
    // 回调通过 lambda 捕获 this，再 static_cast 还原为 DM4310Motor 指针调用成员函数。
    daemon_.Init(10, this, [](void* owner) {
        static_cast<DM4310Motor*>(owner)->OnLost();
    });
}

/**
 * @brief 浮点数线性量化到无符号整数
 *
 * @param value 输入浮点值
 * @param min   物理量下限
 * @param max   物理量上限
 * @param bits  量化位数（如 12、16）
 * @return 量化后的无符号整数
 *
 * 说明：
 *   先 clamp 到 [min, max] 再做线性映射，避免超出协议范围导致溢出或跳变。
 *   映射公式：result = (value - min) * (2^bits - 1) / (max - min)。
 *   量化结果落在 [0, 2^bits - 1] 区间。
 */
uint16_t DM4310Motor::FloatToUint(float value, float min, float max, uint8_t bits) {
    value = std::clamp(value, min, max);
    const float scale = static_cast<float>((1UL << bits) - 1UL);
    return static_cast<uint16_t>((value - min) * scale / (max - min));
}
/**
 * @brief 无符号整数反量化到浮点数
 *
 * @param value 量化值
 * @param min   物理量下限
 * @param max   物理量上限
 * @param bits  量化位数
 * @return 反量化后的浮点值
 *
 * 说明：
 *   与 FloatToUint 互逆。映射公式：
 *     result = value * (max - min) / (2^bits - 1) + min。
 */
float DM4310Motor::UintToFloat(uint16_t value, float min, float max, uint8_t bits) {
    const float scale = static_cast<float>((1UL << bits) - 1UL);
    return static_cast<float>(value) * (max - min) / scale + min;
}

/**
 * @brief FDCAN 接收回调：由 CAN 管理器在收到帧时调用
 *
 * 这里只是把 instance 转换成对应 DM4310Motor 指针，再调用 Decode 解析。
 * FDCAN 管理器要求回调为普通函数指针（不带 this），因此这里用静态函数，
 * 通过 instance->id（即构造函数中写入的 this）找回对象指针。
 *
 * @param instance 触发接收中断的 FDCAN 实例
 */
void DM4310Motor::CanRxCallback(bsp::FdcanInstance* instance) {
    // instance 或 instance->id 为空说明未正确绑定，直接返回。
    if (instance == nullptr || instance->id == nullptr) return;
    static_cast<DM4310Motor*>(instance->id)->Decode(instance);
}

/**
 * @brief 解析 DM 电机反馈帧
 *
 * J4310 反馈帧数据布局（8 字节）：
 *   D[0]      ：ID | ERR << 4，低 4 位是电机 ID，高 4 位是错误码
 *   D[1:2]    ：位置，16bit（高字节在前）
 *   D[3:4]    ：速度，12bit（D[3] 为高 8 位，D[4] 高 4 位为低 4 位）
 *   D[4:5]    ：力矩，12bit，与速度共用 D[4] 的高/低半字节
 *               （D[4] 低 4 位为力矩高 4 位，D[5] 为力矩低 8 位）
 *   D[6]      ：MOS 温度（8bit，单位 ℃）
 *   D[7]      ：转子温度（8bit，单位 ℃）
 *
 * 注意：
 *   本工程要求每台 DM 电机使用唯一的接收 CAN ID，
 *   数据区 ID 仍用于协议校验，防止串帧。
 *
 * @param instance 收到数据的 FDCAN 实例（从中读取 rx_buff/rx_len）
 */
void DM4310Motor::Decode(bsp::FdcanInstance* instance) {
    // 反馈帧必须至少 8 字节，否则丢弃（数据不完整）。
    if (instance->rx_len < 8) return;
    const uint8_t* data = instance->rx_buff;

    /* 解析 ID 和错误码，并校验电机 ID 是否匹配 */
    const uint8_t id_and_error = data[0];
    // D[0] 低 4 位为电机 ID，与本机 motor_id_ 不匹配则丢弃（防串帧）。
    if ((id_and_error & 0x0FU) != motor_id_) return;

    /* 从字节流中提取三段量化值 */
    // 位置：D[1]<<8 | D[2]，共 16bit。
    const uint16_t position_raw = (static_cast<uint16_t>(data[1]) << 8) | data[2];
    // 速度：D[3] 为高 8 位，D[4] 高 4 位为低 4 位，共 12bit。
    const uint16_t velocity_raw = (static_cast<uint16_t>(data[3]) << 4) | (data[4] >> 4);
    // 力矩：D[4] 低 4 位为高 4 位，D[5] 为低 8 位，共 12bit。
    const uint16_t torque_raw   = (static_cast<uint16_t>(data[4] & 0x0F) << 8) | data[5];

    /* 保存电机 ID 和状态码 */
    //U 不是十六进制数字，而是 C/C++ 整数字面量的类型后缀
    measure_.id    = id_and_error & 0x0FU; // 低 4 位：电机 ID
    measure_.state = id_and_error >> 4;    // 高 4 位：错误/状态码

    /* 保存上一拍位置，用于多圈计数 */
    measure_.last_position = measure_.position;

    /* 反量化得到物理量 */
    measure_.position = UintToFloat(position_raw, POSITION_MIN, POSITION_MAX, 16);
    measure_.velocity = UintToFloat(velocity_raw, VELOCITY_MIN, VELOCITY_MAX, 12);
    measure_.torque   = UintToFloat(torque_raw,   TORQUE_MIN,   TORQUE_MAX,   12);

    /* 温度直接是 8bit 整数，单位 ℃ */
    measure_.mos_temperature   = static_cast<float>(data[6]);
    measure_.rotor_temperature = static_cast<float>(data[7]);

    /* 更新多圈计数 */
    UpdateMultiTurn();

    /* 喂狗并标记在线 */
    daemon_.Reload();                 // 看门狗计数复位，表示通信正常
    online_status_ = OnlineState::ONLINE;
}

/**
 * @brief 更新多圈计数
 *
 * 位置反馈是 -π ~ +π 的单圈角度，
 * 通过比较相邻两拍位置差是否跨越 ±π 判断是否过圈：
 *   - delta > +π  ：从 +π 跳到 -π，正方向越过一圈，total_round 减 1；
 *   - delta < -π  ：从 -π 跳到 +π，反方向越过一圈，total_round 加 1；
 *   - 其余情况    ：未跨圈，圈数不变。
 *
 * 注意：第一帧只做初始化，不做计数，避免上电瞬间跳变。
 */
void DM4310Motor::UpdateMultiTurn() {
    // 首帧直接返回，并把 first_frame_ 置为 false，此后开始正常计数。
    if (first_frame_) { first_frame_ = false; return; }

    // 相邻两拍的位置差。
    const float delta = measure_.position - measure_.last_position;

    /* 从 +π 跳到 -π，说明正方向过了一圈，圈数减 1 */
    if (delta > PI)       measure_.total_round--;
    /* 从 -π 跳到 +π，说明反方向过了一圈，圈数加 1 */
    else if (delta < -PI) measure_.total_round++;
}
/**
 * @brief 单次控制计算：根据配置的环路类型计算输出力矩
 *
 * 支持三环级联：
 *   角度环 → 速度环 → 电流/力矩环
 *
 * 环路是否启用由 close_loop_type_mask 决定，
 * 外环类型由 outer_loop_type 决定，避免重复串联。
 *
 * 计算流程：
 *  1. 停止/离线时输出清零，直接返回；
 *  2. 取应用层参考值 controller_.pid_ref；
 *  3. 若为 POSITION_SPEED 模式，参考值直接写入 pos_set，交给驱动器内部闭环，
 *     本地不计算，输出力矩清零后返回；
 *  4. 电机反向则参考值取反；
 *  5. 若外环为角度环且使能，执行角度环 PID，并叠加速度前馈；
 *  6. 若使能速度环，执行速度环 PID，并叠加电流前馈；
 *  7. 若使能电流环，执行电流环 PID；
 *  8. 反馈反向则最终输出取反；
 *  9. 输出力矩限幅到 [TORQUE_MIN, TORQUE_MAX]。
 */
void DM4310Motor::ControlTick() {
    /* 停止或离线时，输出力矩清零，不参与控制 */
    if (working_state_ == WorkingState::STOP || online_status_ == OnlineState::OFFLINE) {
        torque_command_ = 0.0f;
        return;
    }

    /* 纯力矩模式下，应用层参考值直接作为 t_ff；
     * 位置模式下，应用层参考值作为 p_des，
     * 速度、Kp、Kd 和 t_ff 来自 dm_params_。 */
    float reference = controller_.pid_ref;

    /* 位置-速度模式：直接把参考值写入 pos_set，交给 MIT 协议打包发送，
     * 不走本地 PID，驱动器内部闭环。 */
    if (dm4310_params_.mode == DMControlMode::POSITION_SPEED) {
        dm4310_params_.pos_set = reference;
        torque_command_ = 0.0f;
        return;
    }

    /* 电机反向：参考值取反 */
    if (setting_.motor_reverse_flag == Direction::REVERSE) reference = -reference;

    /* 角度环：外环为角度环且使能了角度环 */
    if ((setting_.close_loop_type_mask & static_cast<uint8_t>(LoopType::ANGLE_LOOP)) &&
        setting_.outer_loop_type == LoopType::ANGLE_LOOP) {
        float feedback = measure_.position;

        /* 选择角度反馈源 */
        // 优先级：陀螺仪 -> 外部 -> 电机编码器（默认）。
        if (setting_.angle_feedback_source == FeedbackSource::GYRO_FEED && controller_.gyro_angle_feedback_ptr)
            feedback = *controller_.gyro_angle_feedback_ptr;
        else if (setting_.angle_feedback_source == FeedbackSource::OTHER_FEED && controller_.other_angle_feedback_ptr)
            feedback = *controller_.other_angle_feedback_ptr;

        controller_.angle_PID.Set_Target(reference);
        controller_.angle_PID.Set_Measure(feedback);
        reference = controller_.angle_PID.calculate();

        /* 角度环输出 + 速度前馈 */
        // 若启用了速度前馈且指针有效，则叠加速度前馈量，加快响应。
        if ((setting_.feedforward_mask & FeedforwardType::SPEED) != FeedforwardType::NONE &&
            controller_.speed_feedforward_ptr)
            reference += *controller_.speed_feedforward_ptr;
    }

    /* 速度环：外环为角度环或速度环，且使能了速度环 */
    if ((setting_.close_loop_type_mask & static_cast<uint8_t>(LoopType::SPEED_LOOP)) &&
        (setting_.outer_loop_type == LoopType::ANGLE_LOOP ||
         setting_.outer_loop_type == LoopType::SPEED_LOOP)) {
        float feedback = measure_.velocity;

        /* 选择速度反馈源 */
        // 优先级：陀螺仪 -> 外部 -> 电机编码器（默认）。
        if (setting_.speed_feedback_source == FeedbackSource::GYRO_FEED && controller_.gyro_speed_feedback_ptr)
            feedback = *controller_.gyro_speed_feedback_ptr;
        else if (setting_.speed_feedback_source == FeedbackSource::OTHER_FEED && controller_.other_speed_feedback_ptr)
            feedback = *controller_.other_speed_feedback_ptr;

        controller_.speed_PID.Set_Target(reference);
        controller_.speed_PID.Set_Measure(feedback);
        reference = controller_.speed_PID.calculate();

        /* 速度环输出 + 电流前馈 */
        // 若启用了电流前馈且指针有效，则叠加电流前馈量。
        if ((setting_.feedforward_mask & FeedforwardType::CURRENT) != FeedforwardType::NONE &&
            controller_.current_feedforward_ptr)
            reference += *controller_.current_feedforward_ptr;
    }

    /* 电流/力矩环：使能了电流环就计算 */
    // 电流环是最内环，目标为上游环的输出，反馈为电机当前力矩。
    if (setting_.close_loop_type_mask & static_cast<uint8_t>(LoopType::CURRENT_LOOP)) {
        controller_.current_PID.Set_Target(reference);
        controller_.current_PID.Set_Measure(measure_.torque);
        reference = controller_.current_PID.calculate();
    }

    /* 反馈反向：最终输出取反 */
    if (setting_.feedback_reverse_flag == Direction::REVERSE) reference = -reference;

    /* 输出力矩限幅 */
    torque_command_ = std::clamp(reference, TORQUE_MIN, TORQUE_MAX);
}

/**
 * @brief 按 MIT 协议打包待发送的 8 字节 CAN 数据
 *
 * MIT 帧数据布局（8 字节）：
 *   D[0:1]  ：位置，16bit（高字节在前）
 *   D[2]    ：速度高 8 位
 *   D[3]    ：速度低 4 位 | Kp 高 4 位
 *   D[4]    ：Kp 低 8 位
 *   D[5]    ：Kd 高 8 位
 *   D[6]    ：Kd 低 4 位 | 力矩高 4 位
 *   D[7]    ：力矩低 8 位
 *
 * 注意：
 *   停止、离线或置零命令保持期间发送全零 MIT 参数，
 *   避免旧的 p/v/Kp/Kd 在 t_ff 为零时仍触发驱动器内部位置/速度控制。
 */
void DM4310Motor::PackMITCommand() {
    /* 是否处于有效工作状态 */
    // active = 已使能 && 在线 && 不在命令保持期。
    const bool active = working_state_ == WorkingState::ENABLED &&
                        online_status_ == OnlineState::ONLINE &&
                        command_hold_cycles_ == 0;
    /* 是否走位置-速度模式 */
    const bool position_mode = active && dm4310_params_.mode == DMControlMode::POSITION_SPEED;

    /* 电机反向时打包取反 */
    const float direction = setting_.motor_reverse_flag == Direction::REVERSE ? -1.0f : 1.0f;

    /* 量化各字段 */
    // 位置：位置模式下取 pos_set（可反向），否则取 0。
    const uint16_t position = FloatToUint(position_mode ? direction * dm4310_params_.pos_set : 0.0f,
                                          POSITION_MIN, POSITION_MAX, 16);
    // 速度：位置模式下取 vel_set（可反向），否则取 0。
    const uint16_t velocity = FloatToUint(position_mode ? direction * dm4310_params_.vel_set : 0.0f,
                                          VELOCITY_MIN, VELOCITY_MAX, 12);
    // Kp：位置模式下取 kp_set，量程 [0, 500]，否则取 0。
    const uint16_t kp       = FloatToUint(position_mode ? dm4310_params_.kp_set : 0.0f,
                                          0.0f, 500.0f, 12);
    // Kd：位置模式下取 kd_set，量程 [0, 5]，否则取 0。
    const uint16_t kd       = FloatToUint(position_mode ? dm4310_params_.kd_set : 0.0f,
                                          0.0f, 5.0f, 12);

    /* 位置模式下力矩前馈用 tor_set，否则用力矩环输出 + tor_set */
    const float torque_command = position_mode
        ? direction * dm4310_params_.tor_set
        : torque_command_ + dm4310_params_.tor_set;

    // 力矩：active 时打包上面的 torque_command，否则打包 0。
    const uint16_t torque = FloatToUint(active ? torque_command : 0.0f,
                                        TORQUE_MIN, TORQUE_MAX, 12);

    /* 按协议打包到 tx_buff */
    can_ins_->tx_buff[0] = static_cast<uint8_t>(position >> 8);  // 位置高 8 位
    can_ins_->tx_buff[1] = static_cast<uint8_t>(position);       // 位置低 8 位
    can_ins_->tx_buff[2] = static_cast<uint8_t>(velocity >> 4);  // 速度高 8 位
    // D[3] = 速度低 4 位 << 4 | Kp 高 4 位
    can_ins_->tx_buff[3] = static_cast<uint8_t>((velocity & 0x0F) << 4) | static_cast<uint8_t>(kp >> 8);
    can_ins_->tx_buff[4] = static_cast<uint8_t>(kp);             // Kp 低 8 位
    can_ins_->tx_buff[5] = static_cast<uint8_t>(kd >> 4);        // Kd 高 8 位
    // D[6] = Kd 低 4 位 << 4 | 力矩高 4 位
    can_ins_->tx_buff[6] = static_cast<uint8_t>((kd & 0x0F) << 4) | static_cast<uint8_t>(torque >> 8);
    can_ins_->tx_buff[7] = static_cast<uint8_t>(torque);         // 力矩低 8 位
}

/**
 * @brief 发送一帧 MIT 控制命令
 *
 * @param timeout_us CAN 发送超时时间，单位 us
 * @return true 发送成功或处于 hold 状态；false 发送失败
 *
 * 若处于 command_hold_cycles_ 保持期，则不发送实际 MIT 命令，
 * 只消耗保持计数，避免与置零等命令冲突。
 */
bool DM4310Motor::Transmit(uint64_t timeout_us) {
    if (can_ins_ == nullptr) return false;
    /* 命令保持期间只递减计数，不发送 MIT 帧 */
    // 置零等特殊命令发出后，需要给驱动器留出处理时间，
    // 这段时间内暂停 MIT 控制帧，避免二者冲突。
    if (command_hold_cycles_ != 0) {
        --command_hold_cycles_;
        return true;
    }

    PackMITCommand();
    // 底层 Transmit 返回 1 表示成功，0 表示失败/超时。
    return can_ins_->Transmit(timeout_us) != 0;
}

/**
 * @brief 发送 DM 特殊命令帧（使能、置零、清错、复位等）
 *
 * 特殊帧格式：前 7 字节 0xFF，最后一字节为命令码。
 *
 * @param command 命令码
 */
void DM4310Motor::SendCommand(DMCommand command) {
    if (can_ins_ == nullptr) return;

    // 前 7 字节全部填 0xFF。
    std::memset(can_ins_->tx_buff, 0xFF, sizeof(can_ins_->tx_buff));
    // 末字节写入命令码。
    can_ins_->tx_buff[7] = static_cast<uint8_t>(command);
    can_ins_->SetDLC(8);
    can_ins_->Transmit(1000);

    /* 置零后保持 100 拍，等待驱动器完成 */
    // 置零（校准）需要驱动器内部处理，期间停止发送 MIT 控制帧。
    if (command == DMCommand::ZERO_POSITION) command_hold_cycles_ = 100;
}

/**
 * @brief 使能或停止电机
 *
 * 首次使能时会先发送 MOTOR_MODE 进入电机模式。
 *
 * @param enable true 使能，false 停止
 */
void DM4310Motor::SetEnable(bool enable) {
    // 从停止转为使能时，先发送 MOTOR_MODE 让驱动器进入电机模式。
    if (enable && working_state_ == WorkingState::STOP) SendCommand(DMCommand::MOTOR_MODE);
    working_state_ = enable ? WorkingState::ENABLED : WorkingState::STOP;
    // 停止时力矩指令清零，保证安全。
    if (!enable) {
        torque_command_ = 0.0f;
        controller_.angle_PID.reset();
        controller_.speed_PID.reset();
        controller_.current_PID.reset();
    }
}
/** @brief 校准编码器：发送置零命令，把当前位置作为零点 */
void DM4310Motor::CalibrateEncoder() { SendCommand(DMCommand::ZERO_POSITION); }

/** @brief 清除错误：发送清错命令 */
void DM4310Motor::ClearError() { SendCommand(DMCommand::CLEAR_ERROR); }

/** @brief 复位电机：发送复位命令并回到停止状态 */
void DM4310Motor::Reset() {
    SendCommand(DMCommand::RESET_MODE);
    working_state_ = WorkingState::STOP;
    torque_command_ = 0.0f;
}

/**
 * @brief 掉线处理：看门狗超时后调用
 *
 * 标记离线、停止电机、力矩清零，保证安全。
 * 该函数由 Daemon 管理器在通信超时后通过回调触发。
 */
void DM4310Motor::OnLost() {
    online_status_ = OnlineState::OFFLINE;
    working_state_ = WorkingState::STOP;
    torque_command_ = 0.0f;
    controller_.angle_PID.reset();
    controller_.speed_PID.reset();
    controller_.current_PID.reset();
}

/**
 * @brief 初始化一台 DM 电机并加入管理器
 *
 * @param config 电机初始化配置
 * @return 新创建的 DM4310Motor 指针
 */
DM4310Motor* DM4310MotorManager::Init(const MotorInitConfig& config) {
    DM4310Motor* motor = new DM4310Motor(config);
    motors_.push_back(motor);
    return motor;
}

/** @brief 对所有已注册电机执行一次控制计算 */
void DM4310MotorManager::ControlAll() {
    for (DM4310Motor* motor : motors_) motor->ControlTick();
}

/** @brief 对所有已注册电机执行一次 MIT 命令发送 */
void DM4310MotorManager::TransmitAll() {
    for (DM4310Motor* motor : motors_) motor->Transmit();
}

} // namespace Motor
