//
// Created by LENOVO on 2026/11/15.
//
#ifndef SENTRY_YT2026_FOLD_H
#define SENTRY_YT2026_FOLD_H

#include <cstdint>
#include "INS_Task.h"
#include "i6xconfig.hpp"
#include "Xyaw.h"
#include "Dpicth.h"
#include "Xpicth.h"
#include "arm_math.h"
#include <algorithm>
#include <cmath>
#include <limits>

/**
 * @brief 双 pitch 与小 yaw 的升起、折叠控制
 *
 * 所有角度单位为 rad。
 * 本类统一调用三个轴的 RunControl()，外部不要重复调用。
 */
class fold
{
public:
    /**
     * @brief 获取全局唯一实例
     */
    static fold& Instance()
    {
        static fold instance;  // 首次调用时构造，之后复用
        return instance;
    }

    /**
     * @brief 机构动作状态机
     */
    enum class State : uint8_t
    {
        WAIT_ZERO,      // 等待首次连接和零位标定
        FOLDED,         // 已折叠
        RISING,         // 双 pitch 同时升起
        RAISED,         // 已升起
        YAW_HOME,       // 折叠第一步：小 yaw 回零
        XPITCH_HOME,    // 折叠第二步：小 pitch 回零
        DPITCH_HOME,    // 折叠第三步：大 pitch 回零
        FAULT           // 异常停止
    };

    /** @brief 初始化三个关节驱动，重复调用无副作用 */
    void Init();

    /**
     * @brief 固定周期调用，建议 1 kHz
     * @param remote_online 遥控器是否在线，应包含接收超时判断
     * @param imu 同一次采样的完整 IMU 姿态快照
     */
    void RunControl(
        bool remote_online,
        const modules::InertialSystem::Attitude& imu);

    /** @brief 升起请求：仅在已折叠时接受 */
    bool Rise();

    /** @brief 折叠请求：仅在已升起时接受 */
    bool FoldDown();

    /** @brief 读取当前动作状态 */
    State GetState() const
    {
        return state;
    }

    // 每周期设置角度增量，单位 rad；仅升起完成后采用。
    void SetManualStep(float pitch, float yaw)
    {
        pitch_step = pitch;  // 小 pitch 每周期增量
        yaw_step = yaw;      // yaw 每周期增量
    }

    void UpdateI6xRemote(
    const FSi6XConfig::Output& rc,
    bool run,
    float dt,
    float xyaw_step);

private:
    fold() = default;                       // 单例：构造函数私有
    fold(const fold&) = delete;             // 禁止拷贝构造
    fold& operator=(const fold&) = delete;  // 禁止拷贝赋值

    /** @brief 用 IMU 姿态解算 Xpicth 关节角度与角速度反馈 */
    void UpdatePitchFeedback(
        const modules::InertialSystem::Attitude& imu);

    /** @brief 等三个轴静止后标定零位 */
    bool CalibrateZero();

    /** @brief 三个关节与 IMU 反馈是否全部就绪 */
    bool AllReady() const;

    /** @brief 三个轴是否都在目标位附近 */
    bool AtTargets() const;

    /** @brief 三个轴是否已连续稳定在目标位 */
    bool Reached(uint32_t now);

    /** @brief 切换状态并重启阶段计时 */
    void ChangeState(State next);

    /** @brief 三轴失能并进入故障态 */
    void Stop();

    /** @brief 统一下发三个轴的控制输出 */
    void SendControl();

private:
    bool initialized = false;         // 驱动是否已初始化
    bool calibrated = false;          // 是否已完成零位标定
    bool remote_connected = false;    // 本周期遥控是否在线
    bool imu_feedback_valid = false;  // IMU 反馈是否可用

    float pitch_step = 0.0f;  // 小 pitch 手动增量，rad/周期
    float yaw_step = 0.0f;    // yaw 手动增量，rad/周期

    State state = State::WAIT_ZERO;  // 当前动作状态

    float yaw_target = 0.0f;     // yaw 目标角度，rad
    float dpitch_target = 0.0f;  // 大 pitch 目标角度，rad
    float xpitch_target = 0.0f;  // 小 pitch 目标角度，rad

    // IMU 总 pitch 连续角度，用于跨过 ±180°。
    bool imu_angle_initialized = false;  // 是否已记录首帧角度
    float last_imu_angle = 0.0f;         // 上一帧单圈角度
    float total_imu_angle = 0.0f;        // 累加后的连续角度

    uint32_t stage_start_tick = 0;   // 当前阶段开始时刻，ms
    uint32_t stable_start_tick = 0;  // 到位稳定计时起点，ms
    bool settling = false;           // 是否正在累计稳定时间
};

// 命令层入口，保留原标零、到位和三轴动作顺序。
void FoldCommandTaskStep(const FSi6XConfig::Output& rc, bool run,
                         bool fold_requested, float pitch_step_rad,
                         float yaw_step_rad, bool paused = false);


void FoldI6xRemoteTaskStep(bool allow_motion = true);


#endif //SENTRY_YT2026_FOLD_H
