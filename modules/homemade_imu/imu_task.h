#ifndef SENTRY_YT2026_IMU_TASK_H
#define SENTRY_YT2026_IMU_TASK_H

#include "HOMEMADE_IMU.hpp"
#include "INS_Task.h"

// 复用原来的姿态类型，现有业务代码可直接接收 getAttitude()。
// 任务中包含本头文件，将原对象声明替换为：
// static imu_task ins_sys;
class imu_task {
public:
    using Attitude = modules::InertialSystem::Attitude;

    imu_task() = default;

    // 启动串口接收，数据是否有效由 Attitude::valid 表示。
    HAL_StatusTypeDef init();

    // 读取外置 IMU，完成单位转换、连续航向角和超时处理。
    void update();

    const Attitude& getAttitude() const
    {
        return attitude_;
    }

private:
    static constexpr uint32_t kTimeoutMs = 100U;
    static constexpr float kDegToRad = 0.01745329252f;

    Attitude attitude_{};
    bool initialized_ = false;
    bool have_yaw_ = false;

    void handleYawRounding();
};

#endif // SENTRY_YT2026_IMU_TASK_H