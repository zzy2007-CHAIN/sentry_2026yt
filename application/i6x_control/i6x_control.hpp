#pragma once

#include "i6x.hpp"
#include "i6xconfig.hpp"
#include "INS_Task.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

// 全局 IMU 姿态快照，由 INS 任务周期性刷新。
extern modules::InertialSystem::Attitude attitude;

namespace I6xControl
{
using namespace FSi6XConfig;

// 遥控控制参数，各功能模块按需使用。
constexpr float kMoveSpeed = 2000.0f;      // 底盘平动线速度，mm/s
constexpr float kSpinSpeed = 5.5f;         // 底盘原地旋转角速度，rad/s
constexpr float kDyawSpeed = 5.8f;         // 大 yaw 手动角速度，rad/s
constexpr float kPitchSpeed = 2.0f;        // 小 pitch 手动角速度，rad/s
constexpr float kXyawSpeed = 4.5f;         // 小 yaw 手动角速度，rad/s
constexpr float kWheelSpeed = 730.0f;      // 摩擦轮转子目标转速，rad/s
constexpr float kBurstRotorSpeed = 1780.0f;  // 连发时拨弹盘转子转速，rad/s

constexpr uint8_t kUp = SWITCH_LOW;     // 拨杆在上
constexpr uint8_t kDown = SWITCH_HIGH;  // 拨杆在下

constexpr float kForwardSign = 1.0f;   // 底盘前进方向
constexpr float kLeftSign = -1.0f;     // 底盘左移方向
constexpr float kDyawSign = -1.0f;     // 大 yaw 转动方向
constexpr float kPitchSign = 1.0f;     // 小 pitch 转动方向
constexpr float kXyawSign = -1.0f;     // 小 yaw 转动方向

/**
 * @brief 各遥控控制模块共享的状态
 *
 * UpdateInput() 每周期刷新 rc / imu / dt / run 这几个输入字段；
 * 其余字段由对应模块自己读写，避免各模块内部再各存一份 static。
 */
struct State
{
    FSi6XConfig::Output rc{};                 // 本周期遥控输入快照
    modules::InertialSystem::Attitude imu{};  // 本周期 IMU 姿态快照
    float dt = 0.001f;                        // 控制周期，s
    bool run = false;                         // 整车运行许可（在线且未急停）

    bool vrb_home = false;      // VRB 是否已回原点，由 Xyaw 维护
    bool vrb_active = false;    // VRB 是否已启用，由 Xyaw 维护
    float previous_vrb = 0.0f;  // 上一周期 VRB 值，用于过零检测

    bool dyaw_tracking = false;  // 大 yaw 是否已锁定目标，由 Dyaw 维护
    float dyaw_target = 0.0f;    // 大 yaw 世界系目标角度，rad

    uint8_t previous_c = 0xFFU;  // 上一周期 C 拨杆位置，由 Shoot 维护
    bool single_armed = false;   // 单发已到起点，等待推到终点
    bool reached_end = false;    // 单发已推到终点，等待回起点提交
    bool pending = false;        // 单发已提交，等待摩擦轮就绪
    bool shooting = false;       // 单发进行中，等待拨弹到位
};

/**
 * @brief 取得共享状态的唯一实例
 * @note 只在 RobotTask 中单线程访问，无需加锁
 */
inline State& GetState()
{
    static State state;  // 首次调用时构造，之后复用
    return state;
}

/**
 * @brief 刷新所有遥控控制模块共用的输入快照、控制周期与运行许可
 *
 * 每个控制周期必须先调用本函数，之后各模块再读取 GetState()。
 */
inline void UpdateInput()
{
    static uint32_t previous_tick = HAL_GetTick();  // 上一周期时基

    auto& state = GetState();
    state.rc = ReceiveI6xSnapshot();  // 一次取回一致的遥控数据

    // IMU 快照在屏蔽中断下拷贝，保证一帧数据前后一致。
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    state.imu = attitude;
    __set_PRIMASK(irq);

    const uint32_t now = HAL_GetTick();  // 本周期时基

    // 周期限制在 20 ms 以内，避免调度抖动让积分步长跳变。
    state.dt =
        static_cast<float>(std::min<uint32_t>(now - previous_tick, 20U))
        * 0.001f;

    previous_tick = now;  // 记录本周期时刻

    const auto& sw = state.rc.switch_position;  // 四个拨杆位置

    // 急停：A高、B低、C低、D高；四个 HIGH 是上位机组合。
    const bool emergency_stop =
        sw[SWA] == SWITCH_HIGH &&
        sw[SWB] == SWITCH_LOW &&
        sw[SWC] == SWITCH_LOW &&
        sw[SWD] == SWITCH_HIGH;

    // 遥控在线且未急停，才下发运行许可。
    state.run = state.rc.is_online && !emergency_stop;
}

/**
 * @brief 将去除中位值的摇杆通道换算为 [-1, 1]
 * @param value 已减去中位的通道值
 */
inline float Axis(int16_t value)
{
    // 中位附近的抖动直接当作 0，避免机构漂移。
    if (std::abs(static_cast<int>(value)) < 30)
        return 0.0f;

    // 正负方向量程不对称，分别取对应半程作为分母。
    const float range = value >= 0
        ? SBUSProtocol::CHANNEL_MAX - SBUSProtocol::CHANNEL_CENTER
        : SBUSProtocol::CHANNEL_CENTER - SBUSProtocol::CHANNEL_MIN;

    return std::clamp(value / range, -1.0f, 1.0f);  // 归一化并限幅
}

/**
 * @brief 将去除中位值的旋钮通道换算为 [0, 1]
 * @param value 已减去中位的通道值
 */
inline float Knob(int16_t value)
{
    const float raw = value + SBUSProtocol::CHANNEL_CENTER;  // 还原成原始通道值

    return std::clamp(
        (raw - SBUSProtocol::CHANNEL_MIN) /
            static_cast<float>(SBUSProtocol::CHANNEL_MAX -
                               SBUSProtocol::CHANNEL_MIN),
        0.0f,
        1.0f);  // 按全程归一化并限幅
}
} // namespace I6xControl
