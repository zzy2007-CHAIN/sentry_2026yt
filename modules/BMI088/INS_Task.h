/**
* @file INS_Task.h
 * @brief 惯性解算系统类，整合了传感器、滤波器和姿态算法
 */

#ifndef MODULES_INS_SYSTEM_HPP
#define MODULES_INS_SYSTEM_HPP

#include "Bmi088.h"
#include "lpf.h"
#include "EKF.h"
#include "Config.h"

namespace modules {

/**
 * @class InertialSystem
 * @brief 封装了完整的姿态解算流程
 */
class InertialSystem {
public:
	/**
	 * @brief 最终输出的姿态信息
	 */
	struct Attitude {
		float yaw_deg, pitch_deg, roll_deg;     ///< 欧拉角 (deg)
		float yaw_rad, pitch_rad, roll_rad;		///< 欧拉角（rad）
		float yaw_total;            ///< 累计绝对航向角 (deg) (多圈连续)
		float gyro_rad[3];          ///< 原始角速度 (rad/s)
		float gyro_deg[3];          ///< 转换后的角速度 (deg/s)
		float accel_mps2[3];        ///< 滤波转换后的加速度 (m/s^2)
		int16_t round_count;        ///< 云台/底盘旋转圈数计数
		float last_yaw;             ///< 上一时刻的 Yaw 角，用于判断越界
		float temperature;          ///< 传感器温度 (°C)
	};

	InertialSystem(const sensors::BMI088::HWConfig& imu_hw, uint8_t imu_flags);

	/**
	 * @brief 初始化系统组件 (传感器、滤波器、EKF矩阵)
	 */
	void init();

	/**
	 * @brief 1kHz 频率执行更新，驱动整套数据流水线
	 */
	void update();

	const Attitude& getAttitude() const { return att_; }

private:
	// 默认 1ms
	static constexpr float kDtDefault_ = 0.001f;
	// 最小允许 dt (0.5ms)
	static constexpr float kDtMin_ = 0.0005f;
	// 最大允许 dt (5.0ms)
	static constexpr float kDtMax_ = 0.005f;

	// 标准重力加速度（使用配置中的当地重力加速度）
	static constexpr float kGravityNorm_ = GravityAccel;
	// 模长下限 (低于此值可能是失重)
	static constexpr float kAccNormMin_ = 6.0f;
	// 模长上限 (高于此值可能是剧烈撞击)
	static constexpr float kAccNormMax_ = 13.5f;

	// BMI088 角速度量程配置为 ±2000 dps，转换成弧度约为 ±34.9 rad/s
	static constexpr float kGyroLimitRadps_ = 35.0f;
	// 1 rad = 180 / PI ≈ 57.29578 degrees
	static constexpr float kRadToDeg_ = 57.2957795f;
	// 1 deg = PI / 180 rad
	static constexpr float kDegToRad_ = 0.0174532925f;

	sensors::BMI088 imu_;           ///< BMI088 传感器对象实例
	Attitude att_{};                ///< 姿态数据输出结果集合
	LowPassFilter2p_Info_TypeDef accel_lpf_[3]; ///< 三轴加速度计的二阶低通滤波器

	// 使用 DWT 计算真实更新周期 (dt)，防止 RTOS 任务调度不稳定对姿态积分精度的影响
	uint64_t last_update_timestamp_us_ = 0;

	// 保存上一次可信赖的加速度，在传感器读出异常（如碰撞失重）时暂时代替，提供强鲁棒性增强
	float last_valid_accel_[3] = {0.0f, 0.0f, kGravityNorm_};
	bool has_valid_accel_ = false;

	/**
	 * @brief 内部航向角过零处理（处理 -180 到 180 度的突变截断现象）
	 */
	void handleYawRounding();
};

} // namespace modules

#endif // MODULES_INS_SYSTEM_HPP