//
// Created by LENOVO on 2026/9/26.
//
#ifndef BASIC_FRAMEWORKSB_2026_DM4310_H
#define BASIC_FRAMEWORKSB_2026_DM4310_H
/**
 * @file dm_motor.h
 * @brief 达妙（DM）电机驱动：MIT 协议收发、控制与多电机管理
 *
 * @details
 *   本文件实现了达妙 DM 系列电机（DM-J4310）的驱动封装，
 *   主要包含三部分：
 *     1. DMMotorMeasure —— 解码后的电机反馈测量值结构体；
 *     2. DMMotor —— 单台电机的对象：负责 MIT 协议收发、三环闭环控制、
 *        多圈计数、看门狗离线保护以及使能/置零/清错等特殊命令；
 *     3. DMMotorManager —— 全局单例管理器，负责创建电机并批量执行控制与发送。
 *
 *   MIT 协议说明：
 *     - 反馈帧：驱动器周期性上报位置、速度、力矩、温度等信息；
 *     - 控制帧：上位机下发位置/速度/Kp/Kd/力矩等目标；
 *     - 特殊命令帧：前 7 字节为 0xFF，末字节为命令码（使能、置零、清错、复位）。
 *
 *   本类面向嵌入式实时控制（通常以 1 kHz 周期调用 ControlTick / Transmit）。
 */
#pragma once
#include "motor_def.h"        // Motor 命名空间下的公共数据结构与枚举
#include "PID.h"              // Control::PID 三环 PID 控制器
#include "bsp_can.h"          // bsp::FdcanInstance / FdcanManager
#include "Daemon.h"   // DaemonInstance 通信离线看门狗
#include <cstdint>            // 定长整型
#include <vector>             // DMMotorManager 保存电机指针

namespace Motor {

/**
 * @brief 达妙 MIT 协议反馈帧解码后的测量值
 *
 * @details
 *   每次收到反馈帧后，DMMotor::Decode 会把 8 字节原始数据解码为本结构体，
 *   供控制算法（ControlTick）和上层应用读取。
 *
 * @note 角度单位为 rad，速度单位为 rad/s，力矩为协议映射值（见 .cpp 量程注释）。
 */
struct DM4310Measure {
    uint8_t id = 0;                 ///< 电机反馈帧中的 ID/状态字段（反馈帧 D[0] 低 4 位）。
    uint8_t state = 0;              ///< 驱动器状态字段（反馈帧 D[0] 高 4 位）；
    float velocity = 0.0f;          ///< 当前速度，rad/s（12bit 量化，量程约 [-30, 30]）。
    float last_position = 0.0f;     ///< 上一帧位置，rad；用于多圈计数时判断跨圈方向。
    float position = 0.0f;          ///< 当前单圈位置，范围约为 [-pi, pi] rad（16bit 量化）。
    float torque = 0.0f;            ///< 当前反馈力矩/电流，协议映射范围为 [-10, 10]（12bit 量化）。
    float mos_temperature = 0.0f;   ///< MOS 管温度，摄氏度（直接取自反馈帧 D[6]）。
    float rotor_temperature = 0.0f; ///< 转子/线圈温度，摄氏度（直接取自反馈帧 D[7]）。
    int32_t total_round = 0;        ///< 根据跨越 pi 的位置变化累计的圈数，实现多圈绝对位置。
};

/**
 * @brief 达妙电机 8 字节特殊命令帧的命令码
 *
 * @details
 *   特殊命令帧的发送格式为：前 7 字节全部填充 0xFF，末字节（D[7]）为命令码。
 *   该类
 *   命令用于使能、复位、置零、清错等非周期控制。
 */
enum class DMCommand : uint8_t {
    MOTOR_MODE = 0xFC,   ///< 进入电机模式（首次使能前发送）。
    RESET_MODE = 0xFD,   ///< 复位电机（回到初始状态）。
    ZERO_POSITION = 0xFE,///< 将当前位置写入编码器零点（校准/置零）。
    CLEAR_ERROR = 0xFB   ///< 清除驱动器故障状态。
};

/**
 * @class DMMotor
 * @brief 单台达妙电机的驱动对象
 *
 * @details
 *   每个 DMMotor 对象对应一台物理达妙电机，内部持有：
 *     - FDCAN 实例句柄（can_ins_）：负责收发 MIT 帧；
 *     - 三环 PID 控制器（controller_）：实现角度/速度/电流级联闭环；
 *     - 达妙 MIT 参数（dm_params_）：位置/速度/力矩目标与 Kp/Kd；
 *     - 看门狗（daemon_）：通信超时后触发离线保护。
 *
 *   典型调用流程（由上层电机控制任务以 1 kHz 周期驱动）：
 *     1. FDCAN 中断回调 -> CanRxCallback -> Decode 刷新反馈；
 *     2. ControlTick 根据闭环配置计算输出力矩；
 *     3. Transmit 打包并发送一帧 MIT 控制报文。
 */
class DM4310Motor {
public:
    /**
     * @brief 构造函数：使用电机配置注册 FDCAN 接收实例，并初始化 PID 与离线看门狗
     *
     * @param config 电机初始化配置（含控制逻辑、三环 PID、CAN 硬件、MIT 参数等）
     */
    explicit DM4310Motor(const MotorInitConfig& config);

    /**
     * @brief 执行一次控制周期
     *
     * @details
     *   根据 ControlSetting 中配置的闭环掩码与外环类型，执行级联 PID 计算，
     *   得到本周期力矩指令 torque_command_。通常由电机控制任务以 1 kHz 调用。
     */
    void ControlTick();
    /**
     * @brief 打包并发送一帧 MIT 控制报文
     *
     * @param timeout_us CAN 发送超时时间，单位微秒（默认 1000us）
     * @return true 发送成功（或处于命令保持期）；false 发送失败
     */
    bool Transmit(uint64_t timeout_us = 1000);
    /**
     * @brief 设置当前模式的主参考值
     *
     * @details
     *   纯力矩（TORQUE_ONLY）模式下该值作为力矩前馈 t_ff；
     *   位置（POSITION_SPEED）模式下该值作为位置目标 p_des。
     *   该值最终写入 controller_.pid_ref，作为级联 PID 的期望输入入口。
     *
     * @param ref 参考值
     */
    void SetRef(float ref) { controller_.pid_ref = ref; }

    /**
     * @brief 设置 MIT 位置目标
     *
     * @details 仅 POSITION_SPEED 模式使用，单位为 rad。
     * @param position 位置目标（rad）
     */
    void SetPositionRef(float position) { controller_.pid_ref = position; }

    /**
     * @brief 设置力矩前馈 t_ff
     *
     * @details
     *   纯力矩模式下作为唯一力矩输出；位置模式下作为叠加的力矩前馈。
     *   单位由驱动器 T_MAX（力矩量程）决定。
     *
     * @param torque 力矩前馈值
     */
    void SetTorqueFeedforward(float torque) { dm4310_params_.tor_set = torque; }

    /**
     * @brief 设置 MIT 位置模式的速度上限
     *
     * @details 仅 POSITION_SPEED 模式使用，单位为 rad/s。
     * @param velocity 速度上限（rad/s）
     */
    void SetVelocityLimit(float velocity) { dm4310_params_.vel_set = velocity; }

    /**
     * @brief 设置 MIT 位置模式的比例和微分增益
     *
     * @param kp 位置环比例增益，范围 [0, 500]
     * @param kd 位置环微分增益，范围 [0, 5]
     */
    void SetMITGains(float kp, float kd) { dm4310_params_.kp_set = kp; dm4310_params_.kd_set = kd; }

    /**
     * @brief 切换纯力矩模式和位置-速度模式
     *
     * @param mode 目标控制模式（TORQUE_ONLY / POSITION_SPEED）
     */
    void SetControlMode(DMControlMode mode) { dm4310_params_.mode = mode; }

    /**
     * @brief 切换电机使能状态
     *
     * @details 首次从停止转为使能时，会先发送 MOTOR_MODE 命令进入电机模式。
     * @param enable true 使能；false 停止（输出清零）
     */
    void SetEnable(bool enable);

    /**
     * @brief 请求驱动器将当前位置写入编码器零点
     *
     * @details 发送 ZERO_POSITION 命令，用于校准编码器零点。
     */
    void CalibrateEncoder();

    /**
     * @brief 请求驱动器清除故障状态
     *
     * @details 发送 CLEAR_ERROR 命令。
     */
    void ClearError();

    /**
     * @brief 复位电机
     *
     * @details 发送 RESET_MODE 命令并将本地状态置为停止、力矩清零。
     */
    void Reset();

    /** @brief 获取最近一次有效反馈数据（只读） */
    const DM4310Measure& GetMeasure() const { return measure_; }
    /** @brief 获取本地工作状态（STOP / ENABLED） */
    WorkingState GetWorkingState() const { return working_state_; }
    /** @brief 获取基于 Daemon 的在线状态（ONLINE / OFFLINE） */
    OnlineState GetOnlineStatus() const { return online_status_; }
    /** @brief 获取反馈帧 D[0] 高 4 位的驱动器故障码，0 表示无故障 */
    uint8_t GetErrorCode() const { return measure_.state; }
    /** @brief 获取本周期计算得到的力矩指令 */
    float GetTorqueCommand() const { return torque_command_; }
    /** @brief 获取底层 FDCAN 实例，供特殊通信场景调试使用 */
    bsp::FdcanInstance* GetCanInstance() const { return can_ins_; }

private:
    /**
     * @brief FDCAN C 回调到 C++ 对象成员函数的静态转发入口
     *
     * @details
     *   FDCAN 管理器要求回调函数签名不带 this 指针（普通函数指针），
     *   因此这里用静态函数作为入口，再从 instance->id 取回 DMMotor 对象指针，
     *   转发到非静态成员函数 Decode 完成解析。
     *
     * @param instance 触发接收中断的 FDCAN 实例
     */
    static void CanRxCallback(bsp::FdcanInstance* instance);

    /**
     * @brief 解码 MIT 反馈帧，并刷新测量值、在线看门狗和多圈计数
     *
     * @param instance 收到数据的 FDCAN 实例（从中读取 rx_buff/rx_len）
     */
    void Decode(bsp::FdcanInstance* instance);

    /**
     * @brief 通信超时后的保护处理
     *
     * @details 由看门狗超时回调触发：标记离线、停止电机、力矩清零，保证安全。
     */
    void OnLost();

    /**
     * @brief 发送使能、复位、清错、置零等非周期特殊命令
     *
     * @param command 命令码（DMCommand）
     */
    void SendCommand(DMCommand command);

    /**
     * @brief 将位置、速度、Kp、Kd、力矩映射为 MIT 协议的 8 字节数据并写入 tx_buff
     */
    void PackMITCommand();

    /**
     * @brief 根据相邻两帧位置判断跨圈方向并更新 total_round
     */
    void UpdateMultiTurn();

    /**
     * @brief 将物理量按协议范围线性量化为无符号整数
     *
     * @param value 输入浮点值
     * @param min   物理量下限
     * @param max   物理量上限
     * @param bits  量化位数（如 12、16）
     * @return 量化后的无符号整数
     */
    static uint16_t FloatToUint(float value, float min, float max, uint8_t bits);

    /**
     * @brief 将协议无符号整数线性还原为物理量
     *
     * @param value 量化值
     * @param min   物理量下限
     * @param max   物理量上限
     * @param bits  量化位数
     * @return 反量化后的浮点值
     */
    static float UintToFloat(uint16_t value, float min, float max, uint8_t bits);

    DM4310Measure measure_{};          ///< 最近一次解码后的反馈测量值
    ControlSetting setting_{};          ///< 控制逻辑配置（闭环/前馈/方向/反馈来源）
    Controller controller_{};           ///< 运行时控制器（三环 PID 与各类指针）
    DM_Control_Params dm4310_params_{};     ///< 达妙 MIT 控制参数（目标值与增益）
    WorkingState working_state_ = WorkingState::STOP;   ///< 本地工作状态
    OnlineState online_status_ = OnlineState::OFFLINE;  ///< 在线状态（由看门狗维护）
    float torque_command_ = 0.0f;       ///< 本周期计算得到的力矩指令
    bool first_frame_ = true;           ///< 是否为首帧反馈（首帧跳过跨圈计数）
    uint8_t motor_id_ = 0;              ///< 电机 ID（由 CAN 发送 ID 低 8 位得到，用于协议校验）
    uint16_t command_hold_cycles_ = 0;  ///< 特殊命令保持周期计数（非 0 时不发送 MIT 帧）
    bsp::FdcanInstance* can_ins_ = nullptr; ///< 底层 FDCAN 实例句柄
    DaemonInstance daemon_;             ///< 通信离线看门狗实例
};

/**
 * @class DMMotorManager
 * @brief 达妙电机全局管理器（单例）
 *
 * @details
 *   负责创建 DMMotor 对象、持有其指针，并提供批量控制与发送接口。
 *   使用 Meyers 单例模式（局部静态变量）保证线程安全且延迟初始化。
 */
class DM4310MotorManager {
public:
    /**
     * @brief 获取全局 DM 电机管理器唯一实例
     *
     * @return DMMotorManager& 管理器引用
     */
    static DM4310MotorManager& Instance() {
        static DM4310MotorManager instance;
        return instance;
    }

    /**
     * @brief 创建并注册一个 DM 电机
     *
     * @details 内部 new 一个 DM4310Motor 并把指针保存到 motors_ 容器中。
     * @param config 电机初始化配置
     * @return 新创建的 DM4310Motor 指针（生命周期由管理器持有）
     */
    DM4310Motor* Init(const MotorInitConfig& config);

    /** @brief 对所有已注册电机执行一次控制计算（ControlTick） */
    void ControlAll();

    /** @brief 对所有已注册电机发送当前 MIT 控制帧（Transmit） */
    void TransmitAll();

private:
    DM4310MotorManager() = default;   ///< 私有构造，确保单例
    std::vector<DM4310Motor*> motors_;///< 已注册的电机对象指针列表
};

} // namespace Motor



#endif //BASIC_FRAMEWORKSB_2026_DM4310_H