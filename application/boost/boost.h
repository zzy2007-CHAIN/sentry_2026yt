//
// Created by LENOVO on 2026/11/2.
//
#ifndef SENTRY_YT2026_BOOSTER_H
#define SENTRY_YT2026_BOOSTER_H

#include "DJI.h"
#include "robot_def.h"
#include "arm_math.h"
#include <cstdint>

namespace Booster_2006
{
    enum class State : uint8_t
    {
        NORMAL = 0,
        JAM,
        CONFIRM,
        PROCESS
    };

    struct Data
    {
        float angle = 0.0f;       // 拨弹盘电机连续角度，rad
        float speed = 0.0f;       // 电机角速度，rad/s
        float current = 0.0f;     // 电机实际电流，A
        float target_angle = 0.0f;
        State state = State::NORMAL;
        bool online = false;
    };
}

class boost
{
public:
    static boost& Instance()
    {
        static boost instance;
        return instance;
    }

    ~boost() = default;

    void Init();
    void RunControl(float dt = 0.001f);
    void Update(float dt = 0.001f);

    void SetCommand(const Shoot_Ctrl_Cmd_s& command);
    void SetEnable(bool enable);

    bool IsEnabled() const
    {
        return enabled;
    }

    bool IsOnline() const;
    bool IsReady() const;

    const Booster_2006::Data& GetData() const
    {
        return data;
    }

    Booster_2006::State GetState() const
    {
        return data.state;
    }

    /*
     * M2006 减速比为 36，拨弹盘一圈有 8 个弹位。
     * 这是电机转子侧每发对应的目标角度。
     */
    static constexpr float LOADER_GEAR_RATIO = 36.0f;
    static constexpr float BULLET_COUNT_PER_ROUND = 8.0f;
    static constexpr float except_gear = 43.0f / 17.0f;

    static constexpr float ONE_BULLET_ANGLE =
        2.0f * PI * LOADER_GEAR_RATIO /
        (BULLET_COUNT_PER_ROUND * except_gear);

    /*
     * 连发目标速度，单位为电机转子 rad/s。
     * 需要根据实际弹频和机构调节。
     */
    static constexpr float BOOST_AHEAD_SPEED = 25.0f;

    /*
     * 反转速度，单位为电机转子 rad/s。
     */
    static constexpr float BOOST_REVERSE_SPEED = 15.0f;

private:
    boost() = default;

    boost(const boost&) = delete;
    boost& operator=(const boost&) = delete;

    void UpdateMeasure();
    void UpdateTarget(float dt);
    void UpdateJamState(float dt);
    void SafetyCheck();

    void SetTargetSpeed(float speed, float dt);
    void AddOneBulletTarget();

    Motor::DJIMotor* motor = nullptr;

    Booster_2006::Data data{};
    Shoot_Ctrl_Cmd_s command{};

    bool initialized = false;
    bool enabled = false;
    bool command_enable = false;

    loader_mode_e last_load_mode = LOAD_STOP;

    float target_angle = 0.0f;
    float jam_time = 0.0f;
    float process_time = 0.0f;


    /*
     * 堵转判断阈值，图片中的参考值为 9.5 A。
     */
    static constexpr float JAM_CURRENT_THRESHOLD = 9.5f;

    /*
     * 堵转持续 0.3 s 后进入确认状态。
     */
    static constexpr float JAM_CONFIRM_TIME = 0.3f;

    /*
     * 堵转时向回退的电机角度。
     * 该值需要根据机构实际调试。
     */
    static constexpr float JAM_BACK_ANGLE =
		PI / 12.0f;

    /*
     * 处理状态持续时间。
     */
    static constexpr float JAM_PROCESS_TIME = 0.2f;

    static constexpr float ANGLE_KP = 12.0f;
    static constexpr float ANGLE_MAX_SPEED = 40.0f;

    static constexpr float SPEED_KP = 0.08f;
    static constexpr float SPEED_MAX_CURRENT = 10.0f;
};

#endif //SENTRY_YT2026_BOOSTER_H
