//
// Created by LENOVO on 2026/10/27.
//

#ifndef BASIC_FRAMEWORKSB_2026_DM4340_H
#define BASIC_FRAMEWORKSB_2026_DM4340_H

#include "motor_def.h"
#include "PID.h"
#include "bsp_can.h"
#include "Daemon.h"

#include <cstdint>
#include <vector>

namespace Motor {

/**
 * 必须与这台 DM4340 驱动器的配置一致。
 *
 * PMAX：寄存器 0x15，位置映射范围 [-p_max, p_max]
 * VMAX：寄存器 0x16，速度映射范围 [-v_max, v_max]
 * TMAX：寄存器 0x17，力矩映射范围 [-t_max, t_max]
 *
 * feedback_period 是位置反馈实际的回绕周期，单位 rad。
 * 未确认反馈是否回绕时填 0，关闭累计计圈。
 * 它不是 PMAX，也不能直接由减速比推定。
 */
struct DM4340Range {
    float p_max = 0.0f;
    float v_max = 0.0f;
    float t_max = 0.0f;
    float feedback_period = 0.0f;
};

struct DM4340Measure {
    uint8_t id = 0;
    uint8_t state = 0;             // 0：失能；1：使能；其他值见手册

    float velocity = 0.0f;         // rad/s
    float last_position = 0.0f;    // rad
    float position = 0.0f;         // rad
    float torque = 0.0f;           // N*m

    float mos_temperature = 0.0f;   // ℃
    float rotor_temperature = 0.0f; // 线圈温度，℃

    // 按 feedback_period 累计的回绕次数。
    // 只有 feedback_period 为 2π 时，才可直接理解为机械圈数。
    int32_t total_round = 0;
};

enum class DM4340Command : uint8_t {
    MOTOR_MODE    = 0xFC,  // 使能
    RESET_MODE    = 0xFD,  // 实际是失能，保留原封装命名
    ZERO_POSITION = 0xFE,  // 保存当前位置为零点
    CLEAR_ERROR   = 0xFB   // 清除故障
};

/**
 * DM4340 MIT 协议封装。
 *
 * 使用前：
 * 1. 驱动器配置为 MIT 模式；
 * 2. CAN 波特率与主控一致，本实现采用经典 CAN；
 * 3. tx_id 对应电机 CAN_ID，建议使用 1~15；
 * 4. rx_id 对应电机 Master ID；
 * 5. 同一总线上，每台电机配置不同的 Master ID。
 *
 * 与 DM4310 一样，控制和特殊命令发送应由同一任务串行调用，
 * 避免同时改写底层 tx_buff。
 */
class DM4340Motor {
public:
    explicit DM4340Motor(const MotorInitConfig& config,
                    const DM4340Range& range);

    DM4340Motor(const DM4340Motor&) = delete;
    DM4340Motor& operator=(const DM4340Motor&) = delete;

    void ControlTick();
    bool Transmit(uint64_t timeout_us = 1000);

    void SetRef(float ref) {
        controller_.pid_ref = ref;
    }

    void SetPositionRef(float position) {
        controller_.pid_ref = position;
    }

    void SetTorqueFeedforward(float torque) {
        dm_params_.tor_set = torque;
    }

    // MIT 模式下为目标速度，不是独立的速度上限。
    void SetVelocityRef(float velocity) {
        dm_params_.vel_set = velocity;
    }

    // 保留 DM4310 的接口名称。
    void SetVelocityLimit(float velocity) {
        SetVelocityRef(velocity);
    }

    void SetMITGains(float kp, float kd) {
        dm_params_.kp_set = kp;
        dm_params_.kd_set = kd;
    }

    // 只切换 MIT 参数的使用方式，不修改驱动器 CTRL_MODE 寄存器。
    void SetControlMode(DMControlMode mode) {
        dm_params_.mode = mode;
    }

    // 沿用 DM4310：
    // true：从 STOP 转为 ENABLED 时发送 FC。
    // false：本地停止，后续发送零输出 MIT 帧，不发送 FD。
    void SetEnable(bool enable);

    void CalibrateEncoder();
    void ClearError();

    // 发送 FD，使驱动器失能，不是 MCU 软件复位。
    void Reset();

    const DM4340Measure& GetMeasure() const {
        return measure_;
    }

    WorkingState GetWorkingState() const {
        return working_state_;
    }

    OnlineState GetOnlineStatus() const {
        return online_status_;
    }

    // 0 和 1 都是正常状态，不当作错误码返回。
    uint8_t GetErrorCode() const {
        return measure_.state <= 1U ? 0U : measure_.state;
    }

    // 原始驱动状态：0 失能，1 使能，大于 1 为驱动状态/故障码。
    uint8_t GetDriverState() const {
        return measure_.state;
    }

    bool IsDriverEnabled() const {
        return measure_.state == 1U;
    }

    float GetTorqueCommand() const {
        return torque_command_;
    }

    float GetTotalPosition() const {
        return measure_.position
             + static_cast<float>(measure_.total_round)
             * range_.feedback_period;
    }

    bsp::FdcanInstance* GetCanInstance() const {
        return can_ins_;
    }

private:
    static void CanRxCallback(bsp::FdcanInstance* instance);

    void Decode(bsp::FdcanInstance* instance);
    void UpdateMultiTurn();
    void OnLost();
    void ResetControllers();

    bool SendCommand(DM4340Command command);
    void PackMITCommand();

    static uint16_t FloatToUint(float value,
                                float min,
                                float max,
                                uint8_t bits);

    static float UintToFloat(uint16_t value,
                             float min,
                             float max,
                             uint8_t bits);

    DM4340Measure measure_{};
    ControlSetting setting_{};
    Controller controller_{};
    DM_Control_Params dm_params_{};
    DM4340Range range_{};

    WorkingState working_state_ = WorkingState::STOP;
    OnlineState online_status_ = OnlineState::OFFLINE;

    float torque_command_ = 0.0f;

    bool first_frame_ = true;
    uint8_t motor_id_ = 0;
    uint16_t command_hold_cycles_ = 0;

    bsp::FdcanInstance* can_ins_ = nullptr;
    DaemonInstance daemon_;
};

class DM4340MotorManager {
public:
    static DM4340MotorManager& Instance() {
        static DM4340MotorManager instance;
        return instance;
    }

    DM4340Motor* Init(const MotorInitConfig& config,
                 const DM4340Range& range);

    void ControlAll();
    void TransmitAll();

private:
    DM4340MotorManager() = default;

    std::vector<DM4340Motor*> motors_;
};

} // namespace Motor

#endif //BASIC_FRAMEWORKSB_2026_DM4340_H
