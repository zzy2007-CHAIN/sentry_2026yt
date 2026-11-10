/**
 * @file motor_def.h
 * @brief 电机通用数据结构与枚举定义（C++ 版）
 *
 * @details
 *   本头文件是整个电机模块的公共基础定义层，被 DJI 电机、达妙（DM）电机等
 *   各具体电机驱动模块共同引用。它集中声明了：
 *     - 闭环控制类型（LoopType）、前馈类型（FeedforwardType）等位掩码枚举；
 *     - 反馈来源（FeedbackSource）、方向（Direction）等配置枚举；
 *     - 电机类型（MotorType）、达妙 MIT 控制模式（DMControlMode）；
 *     - 电机控制逻辑配置（ControlSetting）、运行时控制器（Controller）、
 *       初始化配置（MotorInitConfig）等结构体。
 *
 *   设计目标：
 *     1. 统一各电机驱动的数据结构，避免每个电机各自定义一套字段；
 *     2. 兼容 PID 控制类（Control::PID）与 FDCAN 管理器（bsp::FdcanManager）；
 *     3. 支持三环级联 PID（角度环 -> 速度环 -> 电流/力矩环）与多种前馈模式；
 *     4. 通过结构体聚合方式，在 main 或初始化函数中一次性配置电机参数。
 *
 * @date 2026-3-20
 * @version 1.0
 */

#ifndef MOTOR_DEF_HPP
#define MOTOR_DEF_HPP

#include "PID.h"     // Control::PID 及其 Config，用于三环 PID 配置
#include "bsp_can.h" // bsp::FdcanConfig，用于 CAN 硬件配置
#include <cstdint>   // uint8_t / int32_t 等定长整型
#include <algorithm> // std::clamp

/**
 * @brief 电机控制命名空间
 *
 * 所有电机相关的枚举、结构体、电机类（如 DMMotor）都定义在 Motor 命名空间下，
 * 避免与工程其他模块的符号发生命名冲突。
 */
namespace Motor {

/**
 * @brief 数值限幅宏
 *
 * 将变量 x 限幅到闭区间 [min, max]：
 *   - 若 x <= min，则 x 取 min；
 *   - 若 x >= max，则 x 取 max；
 *   - 否则保持不变。
 *
 * @note
 *   该宏会直接修改传入的变量（原地操作），且参数会被多次求值，
 *   因此传入带副作用的表达式（如 x++）会得到未定义行为。
 *   C++ 环境下更推荐使用 std::clamp，本宏主要用于与 C 风格代码兼容。
 */
#define MOTOR_LIMIT_MIN_MAX(x, min, max) (x) = (((x) <= (min)) ? (min) : (((x) >= (max)) ? (max) : (x)))

/**
 * @brief 闭环控制类型位掩码
 *
 * 用于描述电机启用了哪些控制环，以及最外层的控制环类型。
 * 每个枚举值占据独立的二进制位，因此可以用按位或（|）组合多个环。
 *
 * @note
 *   使用位运算组合多个环路，例如：
 *   @code
 *   uint8_t mask = static_cast<uint8_t>(LoopType::SPEED_LOOP) |
 *                  static_cast<uint8_t>(LoopType::CURRENT_LOOP);
 *   @endcode
 *   表示同时启用速度环和电流环（速度环作为外环，电流环作为内环）。
 *
 * 各环含义：
 *   - OPEN_LOOP    ：开环，不进行任何反馈闭环，直接给定输出；
 *   - CURRENT_LOOP ：电流/转矩环，最内环，输出为电流或力矩指令；
 *   - SPEED_LOOP   ：速度环，中间环，以速度为反馈量；
 *   - ANGLE_LOOP   ：角度/位置环，最外环，以角度或位置为反馈量。
 */
enum class LoopType : uint8_t {
    OPEN_LOOP    = 0b0000, ///< 开环
    CURRENT_LOOP = 0b0001, ///< 电流/转矩环
    SPEED_LOOP   = 0b0010, ///< 速度环
    ANGLE_LOOP   = 0b0100, ///< 角度/位置环
};

/**
 * @brief 前馈控制类型位掩码
 *
 * 前馈（Feedforward）用于在反馈闭环之外，直接叠加一个与目标相关的前置量，
 * 以加快系统响应、减小跟踪误差。与 LoopType 一样，多个前馈可用按位或组合。
 *
 * 各值含义：
 *   - NONE    ：不使用前馈；
 *   - CURRENT ：电流/力矩前馈；
 *   - SPEED   ：速度前馈；
 *   - ANGLE   ：角度前馈。
 */
enum class FeedforwardType : uint8_t {
    NONE    = 0b0000, ///< 无前馈
    CURRENT = 0b0001, ///< 电流/力矩前馈
    SPEED   = 0b0010, ///< 速度前馈
    ANGLE   = 0b0100, ///< 角度前馈
};

/**
 * @brief FeedforwardType 按位与运算符重载
 *
 * 使 FeedforwardType 枚举可以直接参与按位与运算，例如：
 * @code
 * if ((setting_.feedforward_mask & FeedforwardType::SPEED) != FeedforwardType::NONE) { ... }
 * @endcode
 * 用于判断某个前馈位是否被启用。
 *
 * @param a 左操作数
 * @param b 右操作数
 * @return 按位与后的 FeedforwardType
 */
constexpr FeedforwardType operator&(FeedforwardType a, FeedforwardType b) noexcept {
    return static_cast<FeedforwardType>(static_cast<uint32_t>(a) & static_cast<uint32_t>(b));
}

/**
 * @brief FeedforwardType 按位或运算符重载
 *
 * 使 FeedforwardType 枚举可以直接参与按位或运算，用于组合多个前馈类型。
 *
 * @param a 左操作数
 * @param b 右操作数
 * @return 按位或后的 FeedforwardType
 */
constexpr FeedforwardType operator|(FeedforwardType a, FeedforwardType b) noexcept {
    return static_cast<FeedforwardType>(static_cast<uint32_t>(a) | static_cast<uint32_t>(b));
}

/**
 * @brief 反馈来源设定
 *
 * 指定闭环反馈量（角度/速度）来自哪里：
 *   - MOTOR_FEED ：仅使用电机内置编码器反馈（最常用）；
 *   - GYRO_FEED  ：使用陀螺仪/IMU 数据作为反馈（如云台稳像时用陀螺速度）；
 *   - OTHER_FEED ：使用自定义外部反馈（如底盘-云台陀螺仪融合数据），
 *                  此时需要额外提供外部数据指针（Controller 中的 other_*_feedback_ptr）。
 */
enum class FeedbackSource : uint8_t {
    MOTOR_FEED = 0, ///< 仅使用电机内置编码器
    GYRO_FEED  = 1, ///< 使用陀螺仪/IMU数据
    OTHER_FEED = 2  ///< 自定义反馈，比如云台底盘陀螺仪融合数据，需要提供外部数据指针
};

/**
 * @brief 运行方向定义
 *
 * 用于描述电机输出或反馈数据的正负方向是否需要反转：
 *   - NORMAL  ：正常方向，不取反；
 *   - REVERSE ：反向，需要取反。
 *
 * 典型场景：某电机安装方向与正方向定义相反时，通过设置 REVERSE 修正符号。
 */
enum class Direction : uint8_t {
    NORMAL  = 0, ///< 正常方向
    REVERSE = 1  ///< 反向
};

/**
 * @brief 功率限制状态
 *
 * 标识电机当前是否处于功率受限状态（常用于裁判系统超功率限制）：
 *   - NORMAL  ：正常输出，不受限；
 *   - LIMITED ：输出受限，需降低功率。
 */
enum class PowerLimitStatus : uint8_t {
    NORMAL  = 0, ///< 正常功率，不受限
    LIMITED = 1  ///< 功率受限
};

/**
 * @brief 电机工作状态
 *
 * 描述电机本地的工作/使能状态：
 *   - STOP    ：停机，输出为 0；
 *   - ENABLED ：正常使能，参与闭环控制并输出。
 */
enum class WorkingState : uint8_t {
    STOP    = 0, ///< 停机
    ENABLED = 1  ///< 正常使能
};

/**
 * @brief 电机在线状态
 *
 * 描述电机通信是否正常（由看门狗/Daemon 维护）：
 *   - OFFLINE ：离线，长时间未收到反馈帧；
 *   - ONLINE  ：在线，反馈正常。
 */
enum class OnlineState : uint8_t
{
    OFFLINE = 0, // 离线
    ONLINE  = 1  // 在线
};

/**
 * @brief 电机类型枚举
 *
 * 标识电机的具体型号，便于在初始化时区分不同电机的特性
 * （如量程、协议、默认参数等）。
 *
 * @note
 *   DMJ4310 与 DM3519 枚举值相同（DMJ4310 = DM3519），
 *   二者在控制协议与量程上兼容，因此共享同一枚举值。
 */
enum class MotorType : uint8_t {
    NONE = 0,        ///< 未指定类型
    GM6020,          ///< 大疆 GM6020 云台电机
    M3508,           ///< 大疆 M3508 底盘电机
    M2006,           ///< 大疆 M2006 电机
    DM3519,          ///< 达妙 DM3519 电机
    DMJ4310 = DM3519,///< 达妙 DM-J4310 电机（与 DM3519 协议/量程兼容）
    DM4340,          ///< 达妙 DM4340 电机
};

/**
 * @brief 达妙（DM）MIT 上位机的控制模式
 *
 * MIT 模式允许上位机直接下发位置/速度/力矩目标与 Kp/Kd 增益，
 * 由驱动器内部完成闭环，而不必在本地上位机做 PID。
 *
 * 两种模式：
 *   - TORQUE_ONLY    ：纯力矩模式，p/v/Kp/Kd 均为 0，仅发送 t_ff 力矩前馈；
 *   - POSITION_SPEED ：位置-速度模式，使用 p_des/v_des/Kp/Kd，并可叠加 t_ff 力矩前馈。
 */
enum class DMControlMode : uint8_t {
    TORQUE_ONLY = 0,       ///< p/v/Kp/Kd 均为 0，仅发送 t_ff。
    POSITION_SPEED = 1     ///< 使用 p_des/v_des/Kp/Kd，并可叠加 t_ff。
};

/**
 * @brief 达妙电机特有的控制参数
 *
 * 存放 MIT 协议下需要下发给驱动器的一组目标值与增益：
 *   - pos_set ：位置目标（p_des），单位 rad，仅 POSITION_SPEED 模式使用；
 *   - vel_set ：速度上限（v_des），单位 rad/s，仅 POSITION_SPEED 模式使用；
 *   - tor_set ：力矩前馈（t_ff），TORQUE_ONLY 模式下作为唯一力矩输出，
 *               POSITION_SPEED 模式下作为叠加的前馈力矩；
 *   - kp_set  ：位置环比例增益，范围 [0, 500]；
 *   - kd_set  ：位置环微分增益，范围 [0, 5]；
 *   - mode    ：当前控制模式（TORQUE_ONLY 或 POSITION_SPEED）。
 */
struct DM_Control_Params {
    float pos_set = 0;   ///< 位置目标 p_des（rad）
    float vel_set = 0;   ///< 速度上限 v_des（rad/s）
    float tor_set = 0;   ///< 力矩前馈 t_ff
    float kp_set  = 0;   ///< 位置环比例增益 Kp（范围 [0,500]）
    float kd_set  = 0;   ///< 位置环微分增益 Kd（范围 [0,5]）
    DMControlMode mode = DMControlMode::TORQUE_ONLY; ///< 当前控制模式
};

/**
 * @brief 电机控制逻辑配置
 *
 * @details
 *   该结构体决定了电机如何进行闭环计算、数据流向以及正反转换向。
 *   它在初始化时一次性配置，运行期间一般不再改变。
 *
 * 字段说明：
 *   - outer_loop_type      ：最外层闭环类型，决定级联 PID 的入口环
 *                            （例如外环为 ANGLE_LOOP 时依次串角度环、速度环、电流环）；
 *   - close_loop_type_mask ：启用的闭环掩码（LoopType 按位或组合），
 *                            即实际参与计算的闭环类型集合；
 *   - feedforward_mask     ：启用的前馈掩码（FeedforwardType 按位或组合）；
 *   - motor_reverse_flag   ：电机输出是否反向（对最终输出取反）；
 *   - feedback_reverse_flag：反馈数据是否反向（对反馈量取反）；
 *   - angle_feedback_source ：角度反馈来源（电机编码器/陀螺仪/外部）；
 *   - speed_feedback_source ：速度反馈来源（电机编码器/陀螺仪/外部）。
 */
struct ControlSetting {
    LoopType outer_loop_type = LoopType::OPEN_LOOP;              ///< 最外层闭环类型
    uint8_t  close_loop_type_mask = 0;         ///< 启用的闭环掩码 (LoopType 组合)，即启动的闭环类型
    FeedforwardType feedforward_mask = FeedforwardType::NONE;      ///< 启用的前馈掩码

    Direction motor_reverse_flag = Direction::NORMAL;          ///< 电机输出是否反向
    Direction feedback_reverse_flag = Direction::NORMAL;       ///< 反馈数据是否反向

    FeedbackSource angle_feedback_source = FeedbackSource::MOTOR_FEED;  ///< 角度反馈来源
    FeedbackSource speed_feedback_source = FeedbackSource::MOTOR_FEED;  ///< 速度反馈来源

};

/**
 * @brief 电机运行时控制器
 *
 * @details
 *   包含三环 PID 实例及各类前馈/外部反馈指针，由控制算法在每周期实时更新。
 *   与 ControlSetting（静态配置）不同，Controller 保存的是运行时的动态状态。
 *
 * 字段说明：
 *   - gyro_angle_feedback_ptr / gyro_speed_feedback_ptr ：陀螺仪角度/速度反馈指针，
 *     当反馈来源为 GYRO_FEED 时使用；
 *   - other_angle_feedback_ptr / other_speed_feedback_ptr ：外部反馈数据指针，
 *     当反馈来源为 OTHER_FEED 时使用（用于多传感器融合或外部闭环）；
 *   - current_PID / speed_PID / angle_PID ：三环 PID 实例（Control::PID）；
 *   - pid_ref ：级联 PID 的最终期望输入（应用层设置的目标值入口）；
 *   - speed_feedforward_ptr / current_feedforward_ptr ：速度/电流前馈数据指针。
 *
 * @note
 *   所有指针在使用前必须判空（可能为 nullptr）。
 */
struct Controller {

    float *gyro_angle_feedback_ptr = nullptr; ///< 陀螺仪角度反馈指针
    float *gyro_speed_feedback_ptr = nullptr; ///< 陀螺仪速度反馈指针

    // 外部反馈数据指针（用于多传感器融合或外部闭环）
    float *other_angle_feedback_ptr = nullptr; ///< 外部角度反馈指针
    float *other_speed_feedback_ptr = nullptr; ///< 外部速度反馈指针

    // PID 实例 (使用 C++ 类)
    Control::PID current_PID; ///< 电流/力矩环 PID
    Control::PID speed_PID;   ///< 速度环 PID
    Control::PID angle_PID;   ///< 角度环 PID

    float pid_ref = 0; ///< 级联 PID 的最终期望输入
    float *speed_feedforward_ptr = nullptr;    ///< 速度前馈数据指针
    float *current_feedforward_ptr = nullptr;  ///< 电流/力矩前馈数据指针
};

/**
 * @brief 电机初始化配置结构体
 *
 * @details
 *   用于在 main 或初始化函数中一次性定义电机的所有参数，
 *   之后传入具体电机类（如 DMMotor）的构造函数完成初始化。
 *
 * 字段说明：
 *   - motor_type            ：电机型号；
 *   - controller_setting    ：控制逻辑配置（ControlSetting）；
 *   - angle/speed/current_pid_config ：三环 PID 参数配置；
 *   - gyro_* / other_* 指针 ：陀螺仪与外部反馈数据指针；
 *   - can_config            ：CAN 硬件配置（总线句柄、收发 ID、回调等）；
 *   - power_limit_mode      ：功率限制状态；
 *   - mit_mode_enabled      ：是否启用 MIT 模式（如达秒/宇树电机）；
 *   - dm_params             ：达妙电机专用控制参数；
 *   - dm_mode               ：达妙电机模式选择；
 *   - speed/current_feedforward_ptr ：速度/电流前馈数据指针。
 */
struct MotorInitConfig {
    MotorType motor_type = MotorType::NONE; ///< 电机型号

    // 控制参数初始化
    ControlSetting controller_setting; ///< 控制逻辑配置

    // PID 参数配置
    Control::PID::Config angle_pid_config;   ///< 角度环 PID 配置
    Control::PID::Config speed_pid_config;   ///< 速度环 PID 配置
    Control::PID::Config current_pid_config; ///< 电流/力矩环 PID 配置

    float *gyro_angle_feedback_ptr = nullptr; ///< 陀螺仪角度反馈指针
    float *gyro_speed_feedback_ptr = nullptr; ///< 陀螺仪速度反馈指针

    // 外部反馈数据指针（用于多传感器融合或外部闭环）
    float *other_angle_feedback_ptr = nullptr; ///< 外部角度反馈指针
    float *other_speed_feedback_ptr = nullptr; ///< 外部速度反馈指针

    // CAN 硬件配置
    bsp::FdcanConfig can_config; ///< CAN 硬件配置（总线、收发 ID、回调）

    // 功率与特殊模式
    PowerLimitStatus power_limit_mode = PowerLimitStatus::NORMAL; ///< 功率限制状态
    bool mit_mode_enabled = false; ///< 是否启用 MIT 模式 (如达秒/宇树电机)

    // 达妙电机专用
    DM_Control_Params dm_params; ///< 达妙电机控制参数（位置/速度/力矩目标、Kp/Kd、模式）
    uint8_t dm_mode = 0;         ///< 达妙电机模式选择（备用字段）
    float *speed_feedforward_ptr = nullptr;   ///< 速度前馈数据指针
    float *current_feedforward_ptr = nullptr; ///< 电流/力矩前馈数据指针
};

} // namespace Motor

#endif // !MOTOR_DEF_HPP
