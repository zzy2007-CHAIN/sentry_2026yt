//
// Created by LENOVO on 2026/9/26.
//

#ifndef BASIC_FRAMEWORKSB_2026_EKF_H
#define BASIC_FRAMEWORKSB_2026_EKF_H

/**
 ******************************************************************************
 * @file    QuaternionEKF.h
 * @brief   四元数扩展卡尔曼滤波姿态解算
 *          状态量：四元数 + 陀螺零偏
 *          观测量：归一化加速度/重力方向
 *          带卡方检验、自适应增益、渐消因子、零偏限幅
 ******************************************************************************
 */
#ifndef _QUAT_EKF_H
#define _QUAT_EKF_H

#include "Kalman_Filter.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 布尔类型兼容定义 */
#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

/**
 * @brief 四元数 EKF 姿态解算结构体
 *
 * 状态向量 x = [q0, q1, q2, q3, bgx, bgy]
 *  - q0~q3：姿态四元数
 *  - bgx/bgy：陀螺仪 x/y 轴零偏估计
 *  - z 轴零偏通常不估计，因为重力观测量无法观测 yaw 方向漂移
 *
 * 观测向量 z = [ax_norm, ay_norm, az_norm]
 *  - 归一化后的加速度，即重力方向
 */
typedef struct
{
    uint8_t Initialized;                  // 初始化完成标志
    KalmanFilter_t IMU_QuaternionEKF;     // 底层卡尔曼滤波器对象
    uint8_t ConvergeFlag;                 // 收敛标志：1 表示滤波器已收敛
    uint8_t StableFlag;                   // 稳定标志：角速度小且加速度模长接近重力加速度
    uint64_t ErrorCount;                  // 连续未通过卡方检验计数
    uint64_t UpdateCount;                 // 更新次数，用于首次低通滤波初始化

    float q[4];                           // 估计四元数 [q0, q1, q2, q3]
    float GyroBias[3];                    // 陀螺零偏估计 [x, y, z]，z 通常置 0

    float Gyro[3];                        // 去除零偏后的角速度
    float Accel[3];                       // 低通滤波后的加速度

    float OrientationCosine[3];           // 预测重力方向与三轴夹角，用于零偏增益缩放

    float accLPFcoef;                     // 加速度低通滤波系数
    float gyro_norm;                      // 角速度模长
    float accl_norm;                      // 加速度模长
    float AdaptiveGainScale;              // 自适应增益缩放系数

    float Roll;                           // 横滚角，单位：度
    float Pitch;                          // 俯仰角，单位：度
    float Yaw;                            // 偏航角，单位：度

    float YawTotalAngle;                  // 连续偏航角，可超过 ±360

    float Q1;                             // 四元数过程噪声
    float Q2;                             // 陀螺零偏过程噪声
    float R;                              // 加速度观测噪声

    float dt;                             // 姿态更新周期，单位：秒
    mat ChiSquare;                        // 卡方检验矩阵
    float ChiSquare_Data[1];              // 卡方检验统计量
    float ChiSquareTestThreshold;         // 卡方检验阈值
    float lambda;                         // 渐消因子，防止零偏过度收敛

    int16_t YawRoundCount;                // yaw 跨 ±180 的圈数
    float YawAngleLast;                   // 上一拍 yaw 角
} QEKF_INS_t;

extern QEKF_INS_t QEKF_INS;               // 全局四元数 EKF 实例
extern float chiSquare;                   // 兼容外部引用
extern float ChiSquareTestThreshold;      // 兼容外部引用

/**
 * @brief 初始化四元数 EKF
 * @param init_quaternion 初始四元数 [q0, q1, q2, q3]
 * @param process_noise1  四元数过程噪声 Q1，常用 10
 * @param process_noise2  陀螺零偏过程噪声 Q2，常用 0.001
 * @param measure_noise   加速度观测噪声 R，常用 1000000
 * @param lambda          渐消因子，常用 0.9996
 * @param lpf             加速度低通系数，0 表示不低通或特殊处理
 */
void IMU_QuaternionEKF_Init(float* init_quaternion,
                            float process_noise1,
                            float process_noise2,
                            float measure_noise,
                            float lambda,
                            float lpf);

/**
 * @brief 四元数 EKF 更新
 * @param gx,gy,gz 陀螺仪角速度，单位 rad/s
 * @param ax,ay,az 加速度计数据，单位 m/s^2
 * @param dt       更新周期，单位 s
 */
void IMU_QuaternionEKF_Update(QEKF_INS_t *Quat,float Gyro[3],float Accel[3],float dt);

#ifdef __cplusplus
}
#endif

#endif

#endif //BASIC_FRAMEWORKSB_2026_EKF_H
