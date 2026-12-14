/**
 * @file Dpicth.h
 * @brief DM4340 pitch 轴控制类
 * @details 使用 DM4340 电机编码器反馈，
 *          通过角度环和速度环控制 pitch 轴在 0~90° 范围内运动。
 */

#ifndef SENTRY_YT2026_DPICTH_H
#define SENTRY_YT2026_DPICTH_H

#include "DM4340.h"
#include <cstdint>
#include <cmath>

namespace Dpicth_4340
{
    /**
     * @brief pitch 轴实时状态数据
     */
    struct DpicthData
    {
        float motor_angle = 0.0f;        ///< 电机单圈编码器角度，单位 rad
        float relative_angle = 0.0f;     ///< 相对软件零位角度，单位 rad
        float real_speed = 0.0f;         ///< 实际角速度，单位 rad/s
        float mos_temperature = 0.0f;    ///< MOS 温度，单位 ℃
        float rotor_temperature = 0.0f;  ///< 转子温度，单位 ℃
    };
}

class Dpicth
{
public:
    /**
     * @brief 获取 Dpicth 单例
     */
    static Dpicth& Instance()
    {
        static Dpicth instance;
        return instance;
    }

    ~Dpicth() = default;

    /**
     * @brief 初始化 DM4340 pitch 电机
     */
    void Init();

    /**
     * @brief 初始化 pitch 控制
     */
    void InitRobotControl();

    /**
     * @brief 获取 pitch 控制是否已经初始化
     */
    bool IsRobotControlInitialized() const
    {
        return robot_control_initialized;
    }

    /**
     * @brief pitch 轴固定周期控制入口
     */
    void RunControl();

    /**
     * @brief 更新编码器反馈、保护状态和控制目标
     */
    void Update();

    /**
     * @brief 设置 pitch 输出许可
     * @param enable true 允许输出，false 停止输出
     */
    void SetEnable(bool enable);

    /**
     * @brief 获取当前实际输出是否允许
     */
    bool IsEnabled() const
    {
        return pitch_enabled;
    }

    /**
     * @brief 设置相对软件零位的目标角度
     * @param angle 目标角度，单位 rad
     * @details 目标会限制在 0~90° 范围内。
     */
    void SetTargetAngle(float angle);

    /**
     * @brief 将当前位置设为软件零位
     * @details 调用前应将 pitch 机构放到最低位置。
     */
    bool SetCurrentAsZero();

    /**
     * @brief 获取 pitch 实时状态
     */
    const Dpicth_4340::DpicthData& GetData() const
    {
        return data;
    }

    /**
     * @brief 获取当前相对角度
     */
    float GetRelativeAngle() const
    {
        return data.relative_angle;
    }

    /**
     * @brief 获取当前实际速度
     */
    float GetRealSpeed() const
    {
        return data.real_speed;
    }

    /**
     * @brief 获取当前目标角度
     */
    float GetTargetAngle() const
    {
        return target_angle;
    }

    /**
     * @brief 获取电机是否在线
     */
    bool IsOnline() const;

    /**
     * @brief 获取 pitch 是否处于可运行状态
     */
    bool IsReady() const;

    /**
     * @brief 获取 DM4340 驱动器状态码
     */
    uint8_t GetMotorState() const;
    uint8_t GetDriverState() const;

private:
    Dpicth() = default;

    Dpicth(const Dpicth&) = delete;
    Dpicth& operator=(const Dpicth&) = delete;

    /**
     * @brief 更新编码器测量值
     */
    void UpdateMeasure();

    /**
     * @brief 生成本周期角度环目标
     */
    void PitchMotionPlan();

    /**
     * @brief 执行输出保护检查
     */
    void SafetyCheck();

    /**
     * @brief 将目标限制到 0~90° 范围
     */
    float LimitTarget(float angle) const;

    /**
     * @brief 获取编码器连续角度
     */
    float GetMotorTotalAngle() const;

    /**
     * @brief 通用数值限幅
     */
    static float Constrain(float value, float min, float max);

private:
    Motor::DM4340Motor* motor = nullptr;

    Dpicth_4340::DpicthData data{};

    bool initialized = false;
    bool robot_control_initialized = false;

    bool pitch_enabled = false;
    bool enable_requested = false;

    bool zero_position_valid = false;
    bool target_valid = false;

    float target_angle = 0.0f;

    /**
     * @brief 软件零位对应的电机连续角度
     */
    float zero_motor_total_angle = 0.0f;

    /**
     * @brief pitch 正方向
     * @details +1 表示编码器正方向为 pitch 抬升方向；
     *          -1 表示编码器正方向与 pitch 抬升方向相反。
     */
    float pitch_direction = 1.0f;

    /** @name 4340 MIT 参数 */
    /** @{ */
    float DPITCH_MIT_Kp = 10.0f;             ///< MIT 位置增益，范围 [0, 500]0]
    float DPITCH_MIT_Kd = 0.5f;              ///< MIT 速度增益，范围 [0, 5]
    float DPITCH_Direction = 1.0f;       ///< 1：编码器正向为逆时针；-1：方向相反
    float DPITCH_Mos_Max_Temperature = 90.0f;  ///< MOS 最大允许温度
    float DPITCH_Rotor_Max_Temperature = 110.0f;///< 转子最大允许温度
    /** @} */

    static constexpr float DPITCH_P_MAX = 12.5f;
    static constexpr float DPITCH_V_MAX = 10.0f;
    static constexpr float DPITCH_T_MAX = 28.0f;
    static constexpr float DPITCH_FEEDBACK_PERIOD = 0.0f;

    // pitch 角度范围，单位 rad
    static constexpr float DPITCH_MIN_ANGLE = -1.57079632679f;
    static constexpr float DPITCH_MAX_ANGLE = 0.0f;

};

#endif // SENTRY_YT2026_DPICTH_H
