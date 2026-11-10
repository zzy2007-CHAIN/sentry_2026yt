//
// Created by LENOVO on 2026/10/27.
//

#include "DM4340.h"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace Motor {

DM4340Motor::DM4340Motor(const MotorInitConfig& config,
               const DM4340Range& range)
    : setting_(config.controller_setting),
      dm_params_(config.dm_params),
      range_(range) {
    // 不使用未经确认的默认映射量程。
    if (!std::isfinite(range_.p_max) || range_.p_max <= 0.0f ||
        !std::isfinite(range_.v_max) || range_.v_max <= 0.0f ||
        !std::isfinite(range_.t_max) || range_.t_max <= 0.0f ||
        !std::isfinite(range_.feedback_period) ||
        range_.feedback_period < 0.0f) {
        return;
    }

    // 本封装限定 CAN_ID 为 1~15，避免反馈 ID 与状态字段重叠。
    // 使用默认 1 Mbps 下的经典 CAN，MIT 控制 ID 不带模式偏移。
    if (config.can_config.can_handle == nullptr ||
        config.can_config.tx_id == 0U ||
        config.can_config.tx_id > 0x0FU ||
        config.can_config.rx_id > 0x7FFU ||
        config.can_config.mode != bsp::FdcanMode::Classic_mod) {
        return;
    }

    controller_.angle_PID.Init(config.angle_pid_config);
    controller_.speed_PID.Init(config.speed_pid_config);
    controller_.current_PID.Init(config.current_pid_config);

    controller_.gyro_angle_feedback_ptr =
        config.gyro_angle_feedback_ptr;

    controller_.gyro_speed_feedback_ptr =
        config.gyro_speed_feedback_ptr;

    controller_.other_angle_feedback_ptr =
        config.other_angle_feedback_ptr;

    controller_.other_speed_feedback_ptr =
        config.other_speed_feedback_ptr;

    controller_.speed_feedforward_ptr =
        config.speed_feedforward_ptr;

    controller_.current_feedforward_ptr =
        config.current_feedforward_ptr;

    if (dm_params_.mode == DMControlMode::POSITION_SPEED) {
        controller_.pid_ref = dm_params_.pos_set;
    }

    bsp::FdcanConfig can_config = config.can_config;
    can_config.owner_id = this;
    can_config.callback = CanRxCallback;

    motor_id_ = static_cast<uint8_t>(can_config.tx_id);

    can_ins_ =
        bsp::FdcanManager::Instance().Register(can_config);

    // 沿用 DM4310 的看门狗重载值。
    // 实际超时时间由 DaemonManagerTask 的调用周期决定。
    daemon_.Init(10, this, [](void* owner) {
        static_cast<DM4340Motor*>(owner)->OnLost();
    });
}

uint16_t DM4340Motor::FloatToUint(float value,
                            float min,
                            float max,
                            uint8_t bits) {
    if (!std::isfinite(value)) {
        value = 0.0f;
    }

    value = std::clamp(value, min, max);

    const float scale =
        static_cast<float>((1UL << bits) - 1UL);

    return static_cast<uint16_t>(
        (value - min) * scale / (max - min));
}

float DM4340Motor::UintToFloat(uint16_t value,
                         float min,
                         float max,
                         uint8_t bits) {
    const float scale =
        static_cast<float>((1UL << bits) - 1UL);

    return static_cast<float>(value)
         * (max - min) / scale + min;
}

void DM4340Motor::CanRxCallback(bsp::FdcanInstance* instance) {
    if (instance == nullptr || instance->id == nullptr) {
        return;
    }

    static_cast<DM4340Motor*>(instance->id)->Decode(instance);
}

void DM4340Motor::Decode(bsp::FdcanInstance* instance) {
    if (instance->rx_len != 8U) {
        return;
    }

    const uint8_t* data = instance->rx_buff;

    const uint8_t id = data[0] & 0x0FU;
    if (id != motor_id_) {
        return;
    }

    const uint16_t position_raw =
        (static_cast<uint16_t>(data[1]) << 8)
        | data[2];

    const uint16_t velocity_raw =
        (static_cast<uint16_t>(data[3]) << 4)
        | (data[4] >> 4);

    const uint16_t torque_raw =
        (static_cast<uint16_t>(data[4] & 0x0FU) << 8)
        | data[5];

    measure_.id = id;
    measure_.state = data[0] >> 4;

    measure_.last_position = measure_.position;

    measure_.position = UintToFloat(
        position_raw, -range_.p_max, range_.p_max, 16);

    measure_.velocity = UintToFloat(
        velocity_raw, -range_.v_max, range_.v_max, 12);

    measure_.torque = UintToFloat(
        torque_raw, -range_.t_max, range_.t_max, 12);

    measure_.mos_temperature =
        static_cast<float>(data[6]);

    measure_.rotor_temperature =
        static_cast<float>(data[7]);

    UpdateMultiTurn();

    daemon_.Reload();
    online_status_ = OnlineState::ONLINE;
}

void DM4340Motor::UpdateMultiTurn() {
    if (first_frame_) {
        first_frame_ = false;
        return;
    }

    // PMAX 是映射量程，不能据此认定反馈按 2*PMAX 回绕。
    // 只有明确反馈实际回绕周期后才开启累计。
    const float period = range_.feedback_period;
    if (period <= 0.0f) {
        return;
    }

    const float delta =
        measure_.position - measure_.last_position;

    // 要求相邻有效反馈间的实际位移小于半个回绕周期。
    if (delta > 0.5f * period) {
        --measure_.total_round;
    } else if (delta < -0.5f * period) {
        ++measure_.total_round;
    }
}

void DM4340Motor::ControlTick() {
    if (working_state_ == WorkingState::STOP ||
        online_status_ == OnlineState::OFFLINE ||
        command_hold_cycles_ != 0U ||
        measure_.state != 1U) {
        torque_command_ = 0.0f;
        return;
    }

    float reference = controller_.pid_ref;

    // 仍使用 MIT 报文，由驱动器按 Kp/Kd 进行控制。
    if (dm_params_.mode == DMControlMode::POSITION_SPEED) {
        dm_params_.pos_set = reference;
        torque_command_ = 0.0f;
        return;
    }

    if (setting_.motor_reverse_flag == Direction::REVERSE) {
        reference = -reference;
    }

    // 角度环。
    if ((setting_.close_loop_type_mask &
         static_cast<uint8_t>(LoopType::ANGLE_LOOP)) &&
        setting_.outer_loop_type == LoopType::ANGLE_LOOP) {
        float feedback = measure_.position;

        if (setting_.angle_feedback_source ==
                FeedbackSource::GYRO_FEED &&
            controller_.gyro_angle_feedback_ptr != nullptr) {
            feedback = *controller_.gyro_angle_feedback_ptr;
        } else if (setting_.angle_feedback_source ==
                       FeedbackSource::OTHER_FEED &&
                   controller_.other_angle_feedback_ptr != nullptr) {
            feedback = *controller_.other_angle_feedback_ptr;
        }

        controller_.angle_PID.Set_Target(reference);
        controller_.angle_PID.Set_Measure(feedback);
        reference = controller_.angle_PID.calculate();

        if ((setting_.feedforward_mask &
             FeedforwardType::SPEED) != FeedforwardType::NONE &&
            controller_.speed_feedforward_ptr != nullptr) {
            reference += *controller_.speed_feedforward_ptr;
        }
    }

    // 速度环。
    if ((setting_.close_loop_type_mask &
         static_cast<uint8_t>(LoopType::SPEED_LOOP)) &&
        (setting_.outer_loop_type == LoopType::ANGLE_LOOP ||
         setting_.outer_loop_type == LoopType::SPEED_LOOP)) {
        float feedback = measure_.velocity;

        if (setting_.speed_feedback_source ==
                FeedbackSource::GYRO_FEED &&
            controller_.gyro_speed_feedback_ptr != nullptr) {
            feedback = *controller_.gyro_speed_feedback_ptr;
        } else if (setting_.speed_feedback_source ==
                       FeedbackSource::OTHER_FEED &&
                   controller_.other_speed_feedback_ptr != nullptr) {
            feedback = *controller_.other_speed_feedback_ptr;
        }

        controller_.speed_PID.Set_Target(reference);
        controller_.speed_PID.Set_Measure(feedback);
        reference = controller_.speed_PID.calculate();

        if ((setting_.feedforward_mask &
             FeedforwardType::CURRENT) != FeedforwardType::NONE &&
            controller_.current_feedforward_ptr != nullptr) {
            reference += *controller_.current_feedforward_ptr;
        }
    }

    // 沿用原封装的电流/力矩环接口，反馈使用协议力矩值。
    if (setting_.close_loop_type_mask &
        static_cast<uint8_t>(LoopType::CURRENT_LOOP)) {
        controller_.current_PID.Set_Target(reference);
        controller_.current_PID.Set_Measure(measure_.torque);
        reference = controller_.current_PID.calculate();
    }

    if (setting_.feedback_reverse_flag == Direction::REVERSE) {
        reference = -reference;
    }

    torque_command_ = std::clamp(
        reference, -range_.t_max, range_.t_max);
}

void DM4340Motor::PackMITCommand() {
    const bool active =
        working_state_ == WorkingState::ENABLED &&
        online_status_ == OnlineState::ONLINE &&
        measure_.state == 1U &&
        command_hold_cycles_ == 0U;

    const bool position_mode =
        active &&
        dm_params_.mode == DMControlMode::POSITION_SPEED;

    const float direction =
        setting_.motor_reverse_flag == Direction::REVERSE
        ? -1.0f : 1.0f;

    const uint16_t position = FloatToUint(
        position_mode ? direction * dm_params_.pos_set : 0.0f,
        -range_.p_max, range_.p_max, 16);

    const uint16_t velocity = FloatToUint(
        position_mode ? direction * dm_params_.vel_set : 0.0f,
        -range_.v_max, range_.v_max, 12);

    const uint16_t kp = FloatToUint(
        position_mode ? dm_params_.kp_set : 0.0f,
        0.0f, 500.0f, 12);

    const uint16_t kd = FloatToUint(
        position_mode ? dm_params_.kd_set : 0.0f,
        0.0f, 5.0f, 12);

    // 与 DM4310 保持相同的前馈及方向处理方式。
    const float torque_command =
        position_mode
        ? direction * dm_params_.tor_set
        : torque_command_ + dm_params_.tor_set;

    const uint16_t torque = FloatToUint(
        active ? torque_command : 0.0f,
        -range_.t_max, range_.t_max, 12);

    uint8_t* data = can_ins_->tx_buff;

    data[0] = static_cast<uint8_t>(position >> 8);
    data[1] = static_cast<uint8_t>(position);
    data[2] = static_cast<uint8_t>(velocity >> 4);

    data[3] = static_cast<uint8_t>(
        ((velocity & 0x0FU) << 4) | (kp >> 8));

    data[4] = static_cast<uint8_t>(kp);
    data[5] = static_cast<uint8_t>(kd >> 4);

    data[6] = static_cast<uint8_t>(
        ((kd & 0x0FU) << 4) | (torque >> 8));

    data[7] = static_cast<uint8_t>(torque);
}

bool DM4340Motor::Transmit(uint64_t timeout_us) {
    if (can_ins_ == nullptr) {
        return false;
    }

    if (command_hold_cycles_ != 0U) {
        --command_hold_cycles_;
        return true;
    }

    PackMITCommand();

    can_ins_->SetDLC(8);
    return can_ins_->Transmit(timeout_us) != 0U;
}

bool DM4340Motor::SendCommand(DM4340Command command) {
    if (can_ins_ == nullptr) {
        return false;
    }

    std::memset(
        can_ins_->tx_buff, 0xFF, sizeof(can_ins_->tx_buff));

    can_ins_->tx_buff[7] = static_cast<uint8_t>(command);
    can_ins_->SetDLC(8);

    if (can_ins_->Transmit(1000) == 0U) {
        return false;
    }

    if (command == DM4340Command::ZERO_POSITION) {
        // 沿用 DM4310 的 100 次 Transmit 调用保持期。
        // 这是软件策略，不是手册规定的固定等待时间。
        command_hold_cycles_ = 100;
    }

    return true;
}

void DM4340Motor::ResetControllers() {
    torque_command_ = 0.0f;

    controller_.angle_PID.reset();
    controller_.speed_PID.reset();
    controller_.current_PID.reset();
}

void DM4340Motor::SetEnable(bool enable) {
    if (!enable) {
        working_state_ = WorkingState::STOP;
        ResetControllers();
        return;
    }

    if (working_state_ == WorkingState::STOP) {
        if (command_hold_cycles_ != 0U) {
            return;
        }

        // 发送失败时保留 STOP，允许下一次调用重试。
        if (!SendCommand(DM4340Command::MOTOR_MODE)) {
            return;
        }

        working_state_ = WorkingState::ENABLED;
    }
}

void DM4340Motor::CalibrateEncoder() {
    if (!SendCommand(DM4340Command::ZERO_POSITION)) {
        return;
    }

    // 保存零点后同步清除本地旧的位置目标和累计信息。
    controller_.pid_ref = 0.0f;
    dm_params_.pos_set = 0.0f;

    measure_.total_round = 0;
    first_frame_ = true;

    ResetControllers();
}

void DM4340Motor::ClearError() {
    SendCommand(DM4340Command::CLEAR_ERROR);
}

void DM4340Motor::Reset() {
    // FD 的协议含义为失能。
    working_state_ = WorkingState::STOP;
    ResetControllers();

    SendCommand(DM4340Command::RESET_MODE);
}

void DM4340Motor::OnLost() {
    online_status_ = OnlineState::OFFLINE;
    working_state_ = WorkingState::STOP;

    // 掉线期间可能丢失回绕，恢复后首帧不做跨圈判断。
    first_frame_ = true;

    ResetControllers();
}

DM4340Motor* DM4340MotorManager::Init(const MotorInitConfig& config,
                                 const DM4340Range& range) {
    DM4340Motor* motor = new DM4340Motor(config, range);

    // 参数校验失败时，构造函数不会注册 CAN 和看门狗。
    if (motor->GetCanInstance() == nullptr) {
        delete motor;
        return nullptr;
    }

    motors_.push_back(motor);
    return motor;
}

void DM4340MotorManager::ControlAll() {
    for (DM4340Motor* motor : motors_) {
        motor->ControlTick();
    }
}

void DM4340MotorManager::TransmitAll() {
    for (DM4340Motor* motor : motors_) {
        motor->Transmit();
    }
}

} // namespace Motor