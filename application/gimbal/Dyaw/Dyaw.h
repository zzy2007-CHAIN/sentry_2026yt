/**
 * @file Dyaw.h
 * @brief DM4310 yaw 轴控制类
 * @details MCU 使用板载 IMU yaw 做角度反馈、电机速度做速度反馈，以 MIT 力矩模式驱动。
 *          坐标系与底盘一致：x 轴向前、y 轴向左、yaw 逆时针旋转为正。
 * @date 2026
 * @version 1.0
 */

#ifndef BASIC_FRAMEWORKSB_2026_DYAW_H
#define BASIC_FRAMEWORKSB_2026_DYAW_H

#include "DM4310.h"
#include <cmath>
#include "arm_math.h"
#include "robot_comm.h"
#include "i6xconfig.hpp"


/**
 * @struct DyawData
 * @brief yaw 轴实时状态数据
 */
namespace Dyaw_4310{
    struct DyawDate
    {
        float world_yaw_speed;         // IMU yaw角速度，rad/s
        float relative_angle;          ///< 相对底盘的单圈角度，范围 [-PI, PI)，单位 rad
        float world_yaw;               ///< 云台在世界坐标系（云台板 IMU 上电参考系）下的 yaw，[-PI,PI)，rad；无效为 NaN
        float total_angle;             ///< 相对软件零位的连续角度，单位 rad
        float real_speed;              ///< yaw 轴实际角速度，单位 rad/s
        float mos_temperature;         ///< 驱动器 MOS 温度，单位摄氏度
        float rotor_temperature;       ///< 电机转子温度，单位摄氏度
    };

}


/**
 * @class Dyaw
 * @brief DM4310 yaw 轴控制器
 * @details 本板计算角度环和速度环 PID，输出力矩经 MIT 协议发送。
 *          电机编码器用于相对底盘偏角，底盘实际角速度用于速度前馈。
 */
class Dyaw
{
public:
    static Dyaw& Instance()
    {
        static Dyaw instance; // 局部静态变量，线程安全的单例实现
        return instance;
    }

    ~Dyaw() = default;

    //初始化 yaw 电机及 MIT 参数
    void Init();

    // RobotTask 周期入口：读取本板姿态、收底盘反馈、处理遥控并发送电机力矩
    void RunControl();

    //仅初始化本板 yaw 电机；底盘电机由底盘板初始化
    void InitRobotControl();

    //写入本板 IMU yaw，单位 rad，供电机角度环使用
    void SetImuYaw(float yaw_rad);

    //获取本板 yaw 控制是否已初始化
    bool IsRobotControlInitialized() const { return robot_control_initialized; }

    //读取遥控器、更新本板 yaw 目标，并向底盘板发送运动命令
    void UpdateRobotControl();

    /**
     * @brief yaw 轴控制主循环
     * @details 应在 RTOS 任务中以固定频率调用，建议 1ms/1000Hz。
     */
    void Update();

    /**
     * @brief 使用 DR16 遥控器更新 yaw 轴控制
     * @param remote DR16 最新遥控器数据
     * @param remote_online 遥控器通信是否在线
     * @param chassis_omega 原接口保留参数；当前前馈由 Update() 直接读取底盘实际角速度。
     * @param dt 本次控制周期，单位 s
     * @param yaw_wheel 左拨轮原始通道值，中位为 RC_CH_VALUE_OFFSET
     * @details 双拨杆同时向上时为分离模式，由左拨轮控制云台空间角速度；
     *          通道 0 控制底盘自转，平移始终以云台朝向为正前方。
     *          其他有效非急停档位保持跟随模式，由右摇杆左右控制。
     *          内部自动处理死区、双拨杆急停、
     *          遥控失联处理；IMU 无效时关闭 yaw 输出。
     */
//     void UpdateRemoteControl(const RC_Ctl_t& remote,
//                              bool remote_online,
//                              float chassis_omega,
//                              float dt,
//                              uint16_t yaw_wheel = RC_CH_VALUE_OFFSET);

    void UpdateI6xRemote(
    const FSi6XConfig::Output& rc,
    bool run,
    const modules::InertialSystem::Attitude& imu,
    float dt);

    /** @brief 设置 yaw 输出许可；驱动器在 Init() 中上电使能。 */
    void SetEnable(bool enable);

    /** @brief 获取当前上层是否允许 yaw 轴输出 */
    bool IsEnabled() const { return YawEnabled; }

    /** @brief 设置相对底盘正方向的目标角度，单位 rad */
    void SetTargetAngle(float angle);

    /** @brief 在当前目标上增加角度，单位 rad */
    void AddTargetAngle(float delta_angle);

    /**
     * @brief 按给定角速度积分位置目标
     * @param speed 目标角速度，单位 rad/s
     * @param dt 控制周期，单位 s
     * @note 本函数只生成位置目标，不执行 MCU 端 PID。
     */
    void SetTargetSpeed(float speed, float dt);

    void SetWorldTargetAngle(float angle);

    /** @brief 设置 MIT 的 v_des，单位 rad/s */
    void SetMITTargetSpeed(float speed);

    /** @brief 设置 DM4310 内部 MIT Kp/Kd */
    void SetMITGains(float kp, float kd);

    /** @brief 设置 MIT 力矩前馈 t_ff */
    void SetTorqueFeedforward(float torque);

    /** @brief 将当前位置设为软件零位，不写入电机驱动器永久参数 */
    void SetCurrentAsZero();

    /** @brief 获取 yaw 轴实时状态 */
    const Dyaw_4310::DyawDate& GetData() const { return data; }

    /** @brief 获取云台相对底盘角度，单位 rad */
    float GetRelativeAngle() const { return data.relative_angle; }

    /** @brief 获取 yaw 轴连续角度，单位 rad */
    float GetTotalAngle() const { return data.total_angle; }

    /** @brief 获取 yaw 轴实际角速度，单位 rad/s */
    float GetRealSpeed() const { return data.real_speed; }

    /** @brief 获取目标角度，单位 rad */
    float GetTargetAngle() const { return target_angle; }

    /** @brief 获取底盘跟随所需的 yaw 偏角，单位为整度 */
    int16_t GetChassisOffsetAngle() const;

    /** @brief 检查电机是否在线 */
    bool IsOnline() const;

    /** @brief 检查 yaw 轴是否已完成初始化并取得有效零位 */
    bool IsReady() const
    {
        return initialized &&
               zero_position_valid &&
               IsOnline() &&
               world_target_valid &&
               std::isfinite(data.world_yaw);
    }

    /** @brief 获取 DM4310 驱动器状态码 */
    uint8_t GetMotorState() const;

    /**
     * @brief 将云台坐标系速度转换到底盘坐标系
     * @param gimbal_vx 云台坐标系 x 方向速度
     * @param gimbal_vy 云台坐标系 y 方向速度
     * @param chassis_vx 转换后的底盘坐标系 x 方向速度
     * @param chassis_vy 转换后的底盘坐标系 y 方向速度
     */
    void GimbalToChassis(float gimbal_vx,
                         float gimbal_vy,
                         float& chassis_vx,
                         float& chassis_vy) const;

private:
    /** @brief 私有构造函数 */
    Dyaw() = default;

    /** @name 核心控制逻辑 */
    /** @{ */

    /** @brief 更新电机反馈及 yaw 轴状态 */
    void UpdateMeasure();

    /** @brief 计算并写入本周期 MIT 控制目标 */
    void YawMotionPlan();

    /** @brief 根据遥控、IMU、在线状态及故障决定输出许可，不切换驱动器使能。 */
    void SafetyCheck();

    /** @brief 将角度约束到机械限位及 MIT 协议位置范围内 */
    float LimitTarget(float angle) const;

    /** @brief 获取电机编码器连续多圈角度 */
    float GetMotorTotalAngle() const;

    /** @brief 将角度归一化到 [-PI, PI) */
    static float NormalizeAngle(float angle);

    /** @brief 数值限幅 */
    static float Constrain(float value, float min, float max);

//     /** @brief 将 DR16 通道值转换为 [-1, 1] 并滤除中位抖动 */
//     static float NormalizeRemoteChannel(uint16_t raw);

//     /** @brief 检查拨杆值是否属于 DR16 的三种有效状态 */
//     static bool IsValidRemoteSwitch(uint8_t value);

//     /** @brief 双拨杆同时向上时选择底盘与云台分离模式 */
//     static bool IsSeparatedMode(const RC_Ctl_t& remote);

    /** @} */

private:
    bool YawEnabled = false;          ///< 遥控器的 yaw 输出许可，与电机上电使能独立。
    Motor::DM4310Motor* motor = nullptr;  ///< DM4310 电机实例
    Dyaw_4310::DyawDate data{};                  ///< yaw 轴实时状态

    float world_target_yaw = 0.0f;
    bool world_target_valid = false;
    float chassis_speed_ff = 0.0f;

    float target_angle = 0.0f;        ///< 相对软件零位的目标角度，单位 rad
    float target_speed = 0.0f;        ///< MIT v_des，单位 rad/s
    float torque_feedforward = 0.0f;  ///< MIT t_ff，单位 N*m

    float zero_motor_angle = 0.0f;       ///< 软件零位对应的电机单圈角度
    float zero_motor_total_angle = 0.0f; ///< 软件零位对应的电机连续角度

    bool initialized = false;        ///< 类初始化完成标志
    bool zero_position_valid = false;///< 软件零位有效标志
    bool robot_control_initialized = false; ///< 底盘和 yaw 均已注册
    //正前方对齐时实测的编码器角度。
    static constexpr float DYAW_ZERO_RAD =0.0;

//     RC_Ctl_t remote_data{};           ///< 最近一帧有效遥控器数据
//     uint16_t remote_yaw_wheel = RC_CH_VALUE_OFFSET; ///< 左拨轮，来自 DBUS 原始帧
//     uint32_t last_remote_frame_count = 0U;
//     uint32_t last_remote_tick = 0U;  ///< 最近一帧的接收时间，单位 ms


    /** @name DM4310 MIT 参数 */
    /** @{ */
    float DYaw_MIT_Kp = 2.0f;             ///< MIT 位置增益，范围 [0, 500]0]
    float DYaw_MIT_Kd = 0.0f;              ///< MIT 速度增益，范围 [0, 5]
    float DYaw_Direction = -1.0f;       ///< 1：编码器正向为逆时针；-1：方向相反
    float DYaw_Min_Angle = -12.5f;      ///< yaw 最小机械角，单位 rad
    float DYaw_Max_Angle = 12.5f;       ///< yaw 最大机械角，单位 rad
    float DYaw_Mos_Max_Temperature = 90.0f;  ///< MOS 最大允许温度
    float DYaw_Rotor_Max_Temperature = 110.0f;///< 转子最大允许温度
    /** @} */
//     /** @name DR16 yaw 控制参数 */
//     /** @{ */
//     static constexpr int32_t Remote_Deadband = 15;
//     static constexpr float Remote_Max_Value = 660.0f;
//     static constexpr float Max_Yaw_Speed = 4.0f; ///< 最大云台空间角速度，单位 rad/s
//     static constexpr float Max_Chassis_Speed = 1500.0f; ///< 最大平移速度，单位 mm/s
//     static constexpr float Max_Chassis_Omega = 4.0f; ///< 分离模式通道 0 的最大自转角速度，单位 rad/s
//     static constexpr float Control_Period = 0.001f; ///< 控制周期，单位 s
//     static constexpr uint32_t Remote_Lost_Timeout = 100U; ///< 失联超时，单位 ms


    static constexpr float DYaw_MIT_Position_Min = -3.1415926f;
    static constexpr float DYaw_MIT_Position_Max = 3.1415926f;
    static constexpr float DYaw_MIT_Velocity_Min = -30.0f;
    static constexpr float DYaw_MIT_Velocity_Max = 30.0f;
    static constexpr float DYaw_MIT_Torque_Min = -10.0f;
    static constexpr float DYaw_MIT_Torque_Max = 10.0f;

    // 共享驱动按 ±12.5 解码，换算为 Dyaw 实际的 ±π
    static constexpr float DYaw_Position_Scale =
        DYaw_MIT_Position_Max / 12.5f;

};

// 由遥控采样任务调用；Dyaw 单例在本模块实现中获取。
void DyawControlTaskStep();

#endif // BASIC_FRAMEWORKSB_2026_DYAW_H
