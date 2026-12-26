// HOMEMADE_IMU.h
#pragma once

#include "usart.h"
#include <cstdint>

#pragma once

#include "usart.h"
#include <cstdint>

namespace Home_made_IMU {

    struct imu {
        float gyro_z_dps = 0.0f;
        float yaw_deg = 0.0f;
        uint32_t gyro_tick_ms = 0;
        uint32_t yaw_tick_ms = 0;

        float gyro_dps[3] = {};     // X、Y、Z，单位 °/s
        float angle_deg[3] = {};    // roll、pitch、yaw，单位 °
        float accel_mps2[3] = {};

        uint32_t accel_tick_ms = 0;
        bool accel_valid = false;
        uint32_t sequence = 0;      // 每收到一帧 A2/A3 递增
    };

    HAL_StatusTypeDef Init();                   // 启动 USART10 接收
    bool Read(imu& out, uint32_t max_age_ms);

} // namespace Home_made_IMU
