#include "imu_task.h"
#include <limits>

HAL_StatusTypeDef imu_task::init()
{
    attitude_ = {};
    attitude_.temperature = std::numeric_limits<float>::quiet_NaN();
    have_yaw_ = false;

    const auto status = Home_made_IMU::Init();
    initialized_ = (status == HAL_OK);
    return status;
}

void imu_task::update()
{
    attitude_.valid = false;

    if (!initialized_) {
        return;
    }

    Home_made_IMU::imu sample{};

    if (!Home_made_IMU::Read(sample, kTimeoutMs)) {
        return;
    }

    const uint32_t now = HAL_GetTick();
    const uint32_t gyro_age = now - sample.gyro_tick_ms;
    const uint32_t yaw_age = now - sample.yaw_tick_ms;

    // 欧拉角顺序为 roll、pitch、yaw。
    attitude_.roll_deg = sample.angle_deg[0];
    attitude_.pitch_deg = sample.angle_deg[1];
    attitude_.yaw_deg = sample.angle_deg[2];

    attitude_.roll_rad = attitude_.roll_deg * kDegToRad;
    attitude_.pitch_rad = attitude_.pitch_deg * kDegToRad;
    attitude_.yaw_rad = attitude_.yaw_deg * kDegToRad;

    const bool accel_fresh =
        sample.accel_valid &&
        now - sample.accel_tick_ms <= kTimeoutMs;

    const float invalid = std::numeric_limits<float>::quiet_NaN();

    for (unsigned i = 0; i < 3; ++i) {
        attitude_.gyro_deg[i] = sample.gyro_dps[i];
        attitude_.gyro_rad[i] = sample.gyro_dps[i] * kDegToRad;

        // 未接收加速度或加速度超时时，标记为无效值。
        attitude_.accel_mps2[i] =
            accel_fresh ? sample.accel_mps2[i] : invalid;
    }

    handleYawRounding();

    // 使用两类数据中较早的接收时刻。
    // 重复读取同一份数据时，时间戳与序号均保持原值。
    attitude_.sample_tick = gyro_age >= yaw_age
        ? sample.gyro_tick_ms
        : sample.yaw_tick_ms;

    attitude_.sample_sequence = sample.sequence;
    attitude_.valid = true;
}

void imu_task::handleYawRounding()
{
    if (have_yaw_) {
        const float delta = attitude_.yaw_deg - attitude_.last_yaw;

        if (delta < -180.0f) {
            ++attitude_.round_count;
        } else if (delta > 180.0f) {
            --attitude_.round_count;
        }
    }

    have_yaw_ = true;
    attitude_.last_yaw = attitude_.yaw_deg;

    attitude_.yaw_total =
        attitude_.yaw_deg + 360.0f * attitude_.round_count;
}