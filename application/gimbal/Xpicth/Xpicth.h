//
// Created by LENOVO on 2026/11/2.
//
#ifndef SENTRY_YT2026_XPICTH_H
#define SENTRY_YT2026_XPICTH_H

#include "DM4310.h"
#include "fdcan.h"
#include <cmath>


/**
 * @file Xpicth.h
 * @brief DM4310 pitch 轴控制类
 * @details 角度环使用外部陀螺仪 pitch 反馈，
 *          速度环使用电机编码器反馈，通过 MIT 力矩模式驱动。
 */


namespace Xpicth_4310
{
    struct XpicthData
    {
        float Xpicth_motor_angle = 0.0f;
        float Xpicth_motor_total_angle = 0.0f;
        float Xpicth_imu_pitch = 0.0f;          ///< 陀螺仪 pitch 角度，单位 rad
        float Xpicth_imu_pitch_speed = 0.0f;    ///< 陀螺仪 pitch 角速度，单位 rad/s
        float Xpicth_relative_angle = 0.0f;     ///< 相对软件零位角度，单位 rad
        float Xpicth_real_speed = 0.0f;         ///< 当前用于速度环的实际速度，来自陀螺仪
        float Xpicth_mos_temperature = 0.0f;
        float Xpicth_rotor_temperature = 0.0f;
    };
}

class Xpicth
{
public:
    static Xpicth& Instance()
    {
        static Xpicth instance;
        return instance;
    }

    ~Xpicth() = default;

    void Init();
    void InitRobotControl();

    bool IsRobotControlInitialized() const
    {
        return robot_control_initialized;
    }

    void RunControl();
    void Update();

    /**
 * @brief 更新陀螺仪 pitch 角度和角速度
 * @param pitch_rad 陀螺仪 pitch 角度，单位 rad
 * @param speed_rad_s 陀螺仪 pitch 角速度，单位 rad/s
 */
    // void SetImuPitch(float pitch_rad,float speed_rad_s);

    void SetEnable(bool enable);

    bool IsEnabled() const
    {
        return pitch_enabled;
    }

    void SetTargetAngle(float angle);
    bool SetCurrentAsZero();

    const Xpicth_4310::XpicthData& GetData() const
    {
        return data;
    }

    float GetRelativeAngle() const
    {
        return data.Xpicth_relative_angle;
    }

    float GetRealSpeed() const
    {
        return data.Xpicth_real_speed;
    }

    float GetTargetAngle() const
    {
        return target_angle;
    }

    bool IsOnline() const;
    bool IsReady() const;
    uint8_t GetMotorState() const;

private:
    Xpicth() = default;

    Xpicth(const Xpicth&) = delete;
    Xpicth& operator=(const Xpicth&) = delete;

    void UpdateMeasure();
    void PitchMotionPlan();
    void SafetyCheck();

    float LimitTarget(float angle) const;
    static float Constrain(float value, float min, float max);

private:
    Motor::DM4310Motor* motor = nullptr;
    Xpicth_4310::XpicthData data{};

    bool initialized = false;
    bool robot_control_initialized = false;

    bool pitch_enabled = false;
    bool enable_requested = false;
    bool imu_pitch_valid = false;
    bool zero_position_valid = false;
    bool target_valid = false;

    float imu_pitch = 0.0f;
    float imu_pitch_speed = 0.0f;

    bool imu_pitch_speed_valid = false;
    float zero_imu_pitch = 0.0f;
    float target_angle = 0.0f;

    float zero_motor_total_angle = 0.0f;

    /** @name DM4310 MIT 参数 */
    /** @{ */
    float XPITCH_MIT_Kp = 20.0f;             ///< MIT 位置增益，范围 [0, 500]0]
    float XPITCH_MIT_Kd = 0.7f;              ///< MIT 速度增益，范围 [0, 5]
    float XPITCH_Direction = 1.0f;       ///< 1：编码器正向为逆时针；-1：方向相反
    float XPITCH_Mos_Max_Temperature = 90.0f;  ///< MOS 最大允许温度
    float XPITCH_Rotor_Max_Temperature = 110.0f;///< 转子最大允许温度
    /** @} */

    /** DM4310 参数，必须与驱动器配置一致 */
    static constexpr float XPITCH_P_MAX = 12.5f;
    //速度环输出限幅
    static constexpr float XPITCH_V_MAX = 10.0f;
    //角度环输出限幅
    static constexpr float XPITCH_T_MAX = 10.0f;

    // pitch 角度反馈不使用电机计圈；未确认回绕周期时保持 0。
    static constexpr float XPITCH_FEEDBACK_PERIOD = 0.0f;

    // 目标角相对软件零位：最低位置 0 rad，最高位置 90°。
    static constexpr float XPITCH_MIN_ANGLE = -3.14159265358f;
    static constexpr float XPITCH_MAX_ANGLE = 3.14159265358f;

};

#endif //SENTRY_YT2026_XPICTH_H