/**
 * @file shoot.h
 * @brief 双 M3508 摩擦轮控制器
 * @details 编码器速度反馈，MCU 速度闭环。
 */
#ifndef SENTRY_YT2026_SHOOT_H
#define SENTRY_YT2026_SHOOT_H

#include "DJI.h"
#include "fdcan.h"
#include "i6xconfig.hpp"
#include <cmath>
#include <cstdint>

namespace Shoot_3508
{
    struct ShootData
    {
        float left_speed = 0.0f;      ///< 左电机转子速度，rad/s
        float right_speed = 0.0f;     ///< 右电机转子速度，rad/s

        float left_current = 0.0f;    ///< 左电机反馈电流，A
        float right_current = 0.0f;   ///< 右电机反馈电流，A

        float left_temperature = 0.0f;
        float right_temperature = 0.0f;
    };
}

class Shoot
{
public:
    static Shoot& Instance()
    {
        static Shoot instance;
        return instance;
    }

    ~Shoot() = default;

    /** @brief 注册两个 M3508，初始化后禁止输出 */
    void Init();

    /**
     * @brief 周期入口：更新反馈、保护检查、计算两个电机的速度环
     * @note 本函数不发送 CAN，由任务统一调用 TransmitAll()。
     */
    void RunControl();

    /** @brief 更新反馈、保护状态和速度目标 */
    void Update();

    /** @brief 设置输出许可；关闭时清零目标速度 */
    void SetEnable(bool enable);

    /**
     * @brief 设置摩擦轮速度大小，单位为电机转子 rad/s
     * @note 输入非负值，左右转向由方向参数决定。
     */
    void SetTargetSpeed(float speed);

    bool IsOnline() const;

    bool IsEnabled() const
    {
        return output_allowed;
    }

    float GetTargetSpeed() const
    {
        return target_speed;
    }

    const Shoot_3508::ShootData& GetData() const
    {
        return data;
    }

    void UpdateI6xRemote(
    const FSi6XConfig::Output& rc,
    bool run,
    float dt);

private:

    Shoot() = default;
    Shoot(const Shoot&) = delete;
    Shoot& operator=(const Shoot&) = delete;

    void UpdateMeasure();
    void SafetyCheck();
    void ShootMotionPlan();

private:
    Motor::DJIMotor* left_motor = nullptr;
    Motor::DJIMotor* right_motor = nullptr;

    Shoot_3508::ShootData data{};

    bool boost_knob_was_at_end = false;
    bool boost_single_active = false;
    bool initialized = false;
    bool enable_requested = false;
    bool output_allowed = false;

    float target_speed = 0.0f;

    /** 电调 ID，按实际拨码修改，同总线不能重复 */
    static constexpr uint8_t LEFT_MOTOR_ID = 1U;
    static constexpr uint8_t RIGHT_MOTOR_ID = 2U;

    /** 编码器坐标下的左右旋转方向，按机构修改 */
    static constexpr float LEFT_DIRECTION = -1.0f;
    static constexpr float RIGHT_DIRECTION = 1.0f;

    /** 速度环输出电流限制，A */
    static constexpr float MAX_CURRENT = 15.0f;

    /** 电机温度保护阈值，℃，按实际需求调整 */
    static constexpr float MAX_TEMPERATURE = 80.0f;
};

void ShootI6xRemoteTaskStep();

#endif // SENTRY_YT2026_SHOOT_H
