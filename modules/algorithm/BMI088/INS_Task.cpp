//
// Created by LENOVO on 2026/10/2.
//

#include "INS_Task.h"
#include "bsp_dwt.h"
#include "basic_math.h"
#include <cmath>

namespace modules {

InertialSystem::InertialSystem(const sensors::BMI088::HWConfig& imu_hw, uint8_t imu_flags)
    : imu_(imu_hw, imu_flags) {}

/**
 * @brief 系统初始化逻辑
 */
HAL_StatusTypeDef InertialSystem::init() {
    initialized_ = false;
    att_ = {};
    last_update_timestamp_us_ = 0;
    has_valid_accel_ = false;
    // 1. 配置温控 PID 参数，是否开启温控由传入的 imu_flags 决定
    Control::PID::Config temp_cfg;
    temp_cfg.kp = 100.0f;
    temp_cfg.ki = 10.0f;
    temp_cfg.max_out = 500.0f;
    temp_cfg.improve_flags = Control::PID::IntegralLimit | Control::PID::TrapezoidIntegral;
    temp_cfg.integral_limit = 300.0f;

    // 2. 初始化 IMU 传感器
    const auto status = imu_.init(&temp_cfg);
    if (status != HAL_OK) return status;

    // 3. 初始化加速度计二阶低通滤波器参数 (基于 1000Hz 采样率，30Hz 截止频率的巴特沃斯滤波器设计)
    // 系数决定了滤波器的截断特性：延迟小且能有效滤除电机震动高频噪声
    static float LPF_Alpha[3] = {1.929454039f, -0.931783498f, 0.002329458f};
    for (int i = 0; i < 3; i++) {
        LowPassFilter2p_Init(&accel_lpf_[i], LPF_Alpha);
    }

    // EKF 自行初始化状态转移矩阵及协方差矩阵。
    float initial_quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    IMU_QuaternionEKF_Init(initial_quaternion, 10.0f, 0.001f, 1000000.0f,
                           0.9996f, 0.0f);
    initialized_ = true;
    return HAL_OK;
}

/**
 * @brief 系统主循环：使用 DWT 计算真实 dt -> 采集 -> 滤波 -> 异常值剔除 -> EKF 解算 -> 算圈
 */
void InertialSystem::update() {
    if (!initialized_)
    {
        att_.valid = false;
        return;
    }
    // A. 使用 DWT (数据观察点和跟踪寄存器) 计算真实 dt，防止 RTOS 任务调度不稳定带来的积分误差
    const uint64_t now_us = DWT_GetTimeline_us();
    float dt = kDtDefault_;
    if (last_update_timestamp_us_ != 0) {
        // 计算时间差并将其从微秒 (us) 转换为秒 (s)
        dt = static_cast<float>(now_us - last_update_timestamp_us_) * 1e-6f;
        // 限幅保护：如果系统卡顿导致 dt 过大，会造成积分爆炸，因此将 dt 强制限制在安全区间内
        dt = Math_Constrain(dt, kDtMin_, kDtMax_);
    }
    // last_update_timestamp_us_ = now_us;

    // B. 采集 IMU 数据
    // imu_.update(dt);
    // if (!imu_.IsDataValid()) return; // 读取失败时不积分旧角速度，也不刷新通信时间戳
    // auto& imu_data = imu_.getData();
    imu_.update(dt);

    if (!imu_.IsDataValid())
    {
        // 仅正常等待新样本时，允许短暂沿用已有姿态。
        att_.valid = att_.valid &&
                     imu_.IsWaitingForSample() &&
                     HAL_GetTick() - att_.sample_tick <= 20U;
        return;
    }

    last_update_timestamp_us_ = now_us;
    att_.valid = false;
    auto& imu_data = imu_.getData();

    // C. 加速度低通滤波
    float filtered_accel[3];
    for (int i = 0; i < 3; i++) {
        if (Basic_Math_Is_Invalid_Float(imu_data.accel[i])) {
            filtered_accel[i] = has_valid_accel_ ? last_valid_accel_[i] : 0.0f;
        } else {
            filtered_accel[i] = LowPassFilter2p_Update(&accel_lpf_[i], imu_data.accel[i]);
        }
    }

    // D. 加速度抗异常控制 (鲁棒性增强)
    // 原理：EKF 姿态解算的前提是 "加速度计测量的主要是重力加速度 (1g ≈ 9.81 m/s^2)"。
    // 如果机器人发生剧烈撞击或自由落体，测得的加速度会远偏离 9.81，此时将该数据送入 EKF 会导致姿态“跑飞”。
    // 计算三轴加速度的模长: ||a|| = sqrt(x^2 + y^2 + z^2)
    const float accel_norm = sqrtf(filtered_accel[0] * filtered_accel[0]
                                 + filtered_accel[1] * filtered_accel[1]
                                 + filtered_accel[2] * filtered_accel[2]);

    // 判断数据是否健康：不能是 NaN，且模长必须在合理区间 [6.0, 13.5] 内
    const bool accel_valid = !Basic_Math_Is_Invalid_Float(filtered_accel[0])
                          && !Basic_Math_Is_Invalid_Float(filtered_accel[1])
                          && !Basic_Math_Is_Invalid_Float(filtered_accel[2])
                          && !Basic_Math_Is_Invalid_Float(accel_norm)
                          && (accel_norm > kAccNormMin_)
                          && (accel_norm < kAccNormMax_);

    float accel_in[3];
    if (accel_valid) {
        // 数据健康：更新当前值并备份
        for (int i = 0; i < 3; i++) {
            accel_in[i] = filtered_accel[i];
            last_valid_accel_[i] = filtered_accel[i];
        }
        has_valid_accel_ = true;
    } else if (has_valid_accel_) {
        // 数据异常但有历史备份：沿用上一次的健康数据，欺骗滤波器保持稳定
        for (int i = 0; i < 3; i++) {
            accel_in[i] = last_valid_accel_[i];
        }
    } else {
        // 数据异常且从未有过备份：强制赋予标准的纯 Z 轴重力，防止滤波器初始发散
        accel_in[0] = 0.0f;
        accel_in[1] = 0.0f;
        accel_in[2] = kGravityNorm_;
    }

    // E. 角速度输入保护（NaN 拦截 + 极限幅）
    // BMI088 角速度量程配置为 ±2000 dps，转换成弧度约为 ±34.9 rad/s
    float gyro_in[3] = {imu_data.gyro[0], imu_data.gyro[1], imu_data.gyro[2]};
    for (int i = 0; i < 3; i++) {
        // 拦截总线错误带来的 NaN 值
        if (Basic_Math_Is_Invalid_Float(gyro_in[i])) {
            gyro_in[i] = 0.0f;
        }
        // 截断超过物理极限的离谱数据
        gyro_in[i] = Math_Constrain(gyro_in[i], -kGyroLimitRadps_, kGyroLimitRadps_);
    }

    // F. 姿态解算：调用底层 C 语言 EKF 算法，融合角速度积分与加速度校准
    IMU_QuaternionEKF_Update(&QEKF_INS, gyro_in, accel_in, dt);

    // G. 结果保存与弧度转角度处理
    // 1 rad = 180 / PI ≈ 57.29578 degrees
    att_.yaw_deg   = QEKF_INS.Yaw;
    att_.pitch_deg = QEKF_INS.Pitch;
    att_.roll_deg  = QEKF_INS.Roll;

    att_.yaw_rad   = QEKF_INS.Yaw * kDegToRad_;
    att_.pitch_rad = QEKF_INS.Pitch * kDegToRad_;
    att_.roll_rad  = QEKF_INS.Roll * kDegToRad_;

    for (uint8_t i = 0; i < 3; i++) {
        // 保存弧度角速度 (常用于底层控制器计算)
        att_.gyro_rad[i] = gyro_in[i];
        // 保存角度角速度 (常用于调试和上位机显示)
        att_.gyro_deg[i] = gyro_in[i] * kRadToDeg_;
        // 保存滤波后的加速度
        att_.accel_mps2[i] = accel_in[i];
    }

    att_.temperature = imu_data.temperature;

    if (!std::isfinite(att_.yaw_deg) || !std::isfinite(att_.pitch_deg) ||
        !std::isfinite(att_.roll_deg)) return;
    // H. 累计航向角处理 (处理云台狂转导致的角度截断问题)
    handleYawRounding();
    // 时间和编号属于源采样身份，必须在成功解算处产生，不能在周期发送函数中伪造更新。
    att_.sample_tick = HAL_GetTick();
    ++att_.sample_sequence;
    att_.valid = true;
}

/**
 * @brief 连续航向角累计处理（解决多圈控制时的 -180 到 180 度跳变问题）
 * @note
 * 欧拉角算出来的 Yaw 本身范围被限制在 [-180, 180] 度。
 * 当云台向右转越过 180 度边界时，角度会突变成 -179 度 (180 -> -179)，差值是 -359。
 * 因此：如果当前角减去上次角小于 -180，说明跨越了正边界（转了一圈），需要将圈数加1；反之减1。
 */
void InertialSystem::handleYawRounding() {
    if (att_.yaw_deg - att_.last_yaw < -180.0f) {
        att_.round_count++;  // 正向越界，圈数 +1
    } else if (att_.yaw_deg - att_.last_yaw > 180.0f) {
        att_.round_count--;  // 反向越界，圈数 -1
    }
    att_.last_yaw = att_.yaw_deg; // 更新历史值

    // 绝对航向角 = 圈内相对角 + (圈数 * 360)
    att_.yaw_total = att_.yaw_deg + (att_.round_count * 360.0f);
}

} // namespace modules
