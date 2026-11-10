//
// Created by LENOVO on 2026/9/26.
//
#include "EKF.h"

/* 全局四元数 EKF 实例 */
QEKF_INS_t QEKF_INS;

/**
 * 状态转移矩阵 F 的初始模板：6x6 单位阵
 *
 * 状态量：x = [q0, q1, q2, q3, bgx, bgy]
 * 后续会在 IMU_QuaternionEKF_Update() 中填充左上角 4x4，
 * 在 IMU_QuaternionEKF_F_Linearization_P_Fading() 中填充右上角 4x2。
 */
const float IMU_QuaternionEKF_F[36] = {
    1, 0, 0, 0, 0, 0,
    0, 1, 0, 0, 0, 0,
    0, 0, 1, 0, 0, 0,
    0, 0, 0, 1, 0, 0,
    0, 0, 0, 0, 1, 0,
    0, 0, 0, 0, 0, 1
};

/**
 * 初始协方差矩阵 P：6x6
 *
 * 前 4 个四元数状态初值给很大，表示对初始姿态不信任；
 * 后 2 个零偏状态给 100，其余非对角项给 0.1 防止矩阵奇异。
 */
float IMU_QuaternionEKF_P[36] = {
    100000, 0.1, 0.1, 0.1, 0.1, 0.1,
    0.1, 100000, 0.1, 0.1, 0.1, 0.1,
    0.1, 0.1, 100000, 0.1, 0.1, 0.1,
    0.1, 0.1, 0.1, 100000, 0.1, 0.1,
    0.1, 0.1, 0.1, 0.1, 100, 0.1,
    0.1, 0.1, 0.1, 0.1, 0.1, 100
};

/* 卡尔曼增益 K：6x3 */
float IMU_QuaternionEKF_K[18];

/* 观测雅可比矩阵 H：3x6 */
float IMU_QuaternionEKF_H[18];

/* 内部函数声明 */
static float invSqrt(float x);
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf);

/**
 * @brief 初始化四元数 EKF
 *
 * 状态量：6 维
 * 观测量：3 维
 * 控制量：0 维
 *
 * @param init_quaternion 初始四元数
 * @param process_noise1  四元数过程噪声
 * @param process_noise2  陀螺零偏过程噪声
 * @param measure_noise   加速度观测噪声
 * @param lambda          渐消因子
 * @param lpf             加速度低通系数
 */
void IMU_QuaternionEKF_Init(float* init_quaternion,
                            float process_noise1,
                            float process_noise2,
                            float measure_noise,
                            float lambda,
                            float lpf)
{
    QEKF_INS.Initialized = 1;

    /* 保存噪声参数 */
    QEKF_INS.Q1 = process_noise1;   // 四元数过程噪声
    QEKF_INS.Q2 = process_noise2;   // 零偏过程噪声
    QEKF_INS.R = measure_noise;     // 加速度观测噪声

    /* 卡方检验参数 */
    QEKF_INS.ChiSquareTestThreshold = 1e-8;
    QEKF_INS.ConvergeFlag = 0;
    QEKF_INS.ErrorCount = 0;
    QEKF_INS.UpdateCount = 0;

    /* 渐消因子不能大于 1 */
    if (lambda > 1)
    {
        lambda = 1;
    }
    QEKF_INS.lambda = lambda;

    /* 加速度低通系数 */
    QEKF_INS.accLPFcoef = lpf;

    /* 初始化底层卡尔曼滤波器：状态 6，控制 0，观测 3 */
    Kalman_Filter_Init(&QEKF_INS.IMU_QuaternionEKF, 6, 0, 3);

    /* 初始化卡方检验矩阵：1x1 */
    Matrix_Init(&QEKF_INS.ChiSquare, 1, 1, (float *)QEKF_INS.ChiSquare_Data);

    /* 姿态初始化：只写入四元数状态 */
    for (int i = 0; i < 4; i++)
    {
        QEKF_INS.IMU_QuaternionEKF.xhat_data[i] = init_quaternion[i];
    }

    /*
     * 注册自定义函数，替换底层 KF 的标准步骤：
     * User_Func0_f：观测环节，保存调试矩阵
     * User_Func1_f：F 线性化 + P 渐消
     * User_Func2_f：计算观测雅可比 H
     * User_Func3_f：自定义后验更新 xhat，融合卡方检验和自适应增益
     */
    QEKF_INS.IMU_QuaternionEKF.User_Func0_f = IMU_QuaternionEKF_Observe;
    QEKF_INS.IMU_QuaternionEKF.User_Func1_f = IMU_QuaternionEKF_F_Linearization_P_Fading;
    QEKF_INS.IMU_QuaternionEKF.User_Func2_f = IMU_QuaternionEKF_SetH;
    QEKF_INS.IMU_QuaternionEKF.User_Func3_f = IMU_QuaternionEKF_xhatUpdate;

    /*
     * 跳过底层标准 K 计算和后验更新，
     * 因为这里使用 User_Func3_f 自定义实现。
     */
    QEKF_INS.IMU_QuaternionEKF.SkipEq3 = TRUE;
    QEKF_INS.IMU_QuaternionEKF.SkipEq4 = TRUE;

    /* 拷贝 F 和 P 的初始值 */
    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));
    memcpy(QEKF_INS.IMU_QuaternionEKF.P_data, IMU_QuaternionEKF_P, sizeof(IMU_QuaternionEKF_P));
}

/**
 * @brief 四元数 EKF 更新
 *
 * @param gx,gy,gz 陀螺仪角速度，单位 rad/s
 * @param ax,ay,az 加速度计，单位 m/s^2
 * @param dt 更新周期，单位 s
 */
void IMU_QuaternionEKF_Update(QEKF_INS_t *Quat,float Gyro[3],float Accel[3],float dt)
{
    /* 用于构造 F 矩阵的中间量：0.5 * gyro * dt */
    static float halfgxdt, halfgydt, halfgzdt;
    static float accelInvNorm;

    QEKF_INS.dt = dt;

    /*
     * 陀螺去零偏：
     * Gyro = 测量角速度 - 估计零偏
     * 注意状态中只估计 x/y 零偏，z 零偏后面会强制置 0。
     */
    QEKF_INS.Gyro[0] = Gyro[0] - QEKF_INS.GyroBias[0];
    QEKF_INS.Gyro[1] = Gyro[1]- QEKF_INS.GyroBias[1];
    QEKF_INS.Gyro[2] = Gyro[2] - QEKF_INS.GyroBias[2];

    /* 计算 0.5 * gyro * dt */
    halfgxdt = 0.5f * QEKF_INS.Gyro[0] * dt;
    halfgydt = 0.5f * QEKF_INS.Gyro[1] * dt;
    halfgzdt = 0.5f * QEKF_INS.Gyro[2] * dt;

    /*
     * 先恢复 F 为单位阵模板。
     * 然后填充左上角 4x4 四元数状态转移矩阵：
     * F_q = I + 0.5 * Omega * dt
     */
    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));

    QEKF_INS.IMU_QuaternionEKF.F_data[1] = -halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[2] = -halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[3] = -halfgzdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[6] = halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[8] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[9] = -halfgydt;

    QEKF_INS.IMU_QuaternionEKF.F_data[12] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[13] = -halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[15] = halfgxdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[18] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[19] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[20] = -halfgxdt;

    /*
     * 加速度低通滤波：
     * 一阶低通，降低震动、撞击和异常值对姿态融合的影响。
     * 第一次进入时直接使用当前加速度作为初值。
     */
    if (QEKF_INS.UpdateCount == 0)
    {
        QEKF_INS.Accel[0] = Accel[0];
        QEKF_INS.Accel[1] = Accel[1];
        QEKF_INS.Accel[2] = Accel[2];
    }

    QEKF_INS.Accel[0] = QEKF_INS.Accel[0] * QEKF_INS.accLPFcoef / (QEKF_INS.dt + QEKF_INS.accLPFcoef)
                      + Accel[0] * QEKF_INS.dt / (QEKF_INS.dt + QEKF_INS.accLPFcoef);
    QEKF_INS.Accel[1] = QEKF_INS.Accel[1] * QEKF_INS.accLPFcoef / (QEKF_INS.dt + QEKF_INS.accLPFcoef)
                      + Accel[1] * QEKF_INS.dt / (QEKF_INS.dt + QEKF_INS.accLPFcoef);
    QEKF_INS.Accel[2] = QEKF_INS.Accel[2] * QEKF_INS.accLPFcoef / (QEKF_INS.dt + QEKF_INS.accLPFcoef)
                      + Accel[2] * QEKF_INS.dt / (QEKF_INS.dt + QEKF_INS.accLPFcoef);

    /*
     * 量测向量归一化：
     * 加速度计测量的本质是重力方向，归一化后作为重力方向观测。
     */
    accelInvNorm = invSqrt(QEKF_INS.Accel[0] * QEKF_INS.Accel[0]
                         + QEKF_INS.Accel[1] * QEKF_INS.Accel[1]
                         + QEKF_INS.Accel[2] * QEKF_INS.Accel[2]);

    for (uint8_t i = 0; i < 3; ++i)
    {
        QEKF_INS.IMU_QuaternionEKF.MeasuredVector[i] = QEKF_INS.Accel[i] * accelInvNorm;
    }

    /* 计算角速度模长和加速度模长 */
    QEKF_INS.gyro_norm = 1.0f / invSqrt(QEKF_INS.Gyro[0] * QEKF_INS.Gyro[0]
                                      + QEKF_INS.Gyro[1] * QEKF_INS.Gyro[1]
                                      + QEKF_INS.Gyro[2] * QEKF_INS.Gyro[2]);

    QEKF_INS.accl_norm = 1.0f / accelInvNorm;

    /*
     * 稳定性判断：
     * 角速度较小，且加速度模长接近 9.8 m/s^2，
     * 认为此时载体基本静止或匀速，加速度可用于修正姿态。
     */
    if (QEKF_INS.gyro_norm < 0.3f
        && QEKF_INS.accl_norm > 9.8f - 0.5f
        && QEKF_INS.accl_norm < 9.8f + 0.5f)
    {
        QEKF_INS.StableFlag = 1;
    }
    else
    {
        QEKF_INS.StableFlag = 0;
    }

    /*
     * 设置过程噪声 Q 和观测噪声 R。
     * Q 为 6x6 对角阵：
     *   前 4 个对应四元数，用 Q1 * dt
     *   后 2 个对应零偏，用 Q2 * dt
     * R 为 3x3 对角阵，对应三轴加速度观测噪声。
     */
    QEKF_INS.IMU_QuaternionEKF.Q_data[0]  = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[7]  = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[14] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[21] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[28] = QEKF_INS.Q2 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[35] = QEKF_INS.Q2 * QEKF_INS.dt;

    QEKF_INS.IMU_QuaternionEKF.R_data[0] = QEKF_INS.R;
    QEKF_INS.IMU_QuaternionEKF.R_data[4] = QEKF_INS.R;
    QEKF_INS.IMU_QuaternionEKF.R_data[8] = QEKF_INS.R;

    /* 调用底层卡尔曼滤波更新，内部会调用注册的 User_Funcx_f */
    Kalman_Filter_Update(&QEKF_INS.IMU_QuaternionEKF);

    /* 获取融合后的四元数和零偏估计 */
    QEKF_INS.q[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[0];
    QEKF_INS.q[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[1];
    QEKF_INS.q[2] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[2];
    QEKF_INS.q[3] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[3];

    QEKF_INS.GyroBias[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[4];
    QEKF_INS.GyroBias[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[5];

    /*
     * z 轴零偏不估计。
     * 因为重力观测无法观测 yaw 方向漂移，强行估计容易发散。
     */
    QEKF_INS.GyroBias[2] = 0;

    /* 四元数反解欧拉角，单位转换为度 */
    QEKF_INS.Yaw = atan2f(2.0f * (QEKF_INS.q[0] * QEKF_INS.q[3] + QEKF_INS.q[1] * QEKF_INS.q[2]),
                          2.0f * (QEKF_INS.q[0] * QEKF_INS.q[0] + QEKF_INS.q[1] * QEKF_INS.q[1]) - 1.0f)
                   * 57.295779513f;
    QEKF_INS.Pitch = asinf(-2.0f * (QEKF_INS.q[1] * QEKF_INS.q[3] - QEKF_INS.q[0] * QEKF_INS.q[2]))
                    * 57.295779513f;
    QEKF_INS.Roll = atan2f(2.0f * (QEKF_INS.q[0] * QEKF_INS.q[1] + QEKF_INS.q[2] * QEKF_INS.q[3]),
                            2.0f * (QEKF_INS.q[0] * QEKF_INS.q[0] + QEKF_INS.q[3] * QEKF_INS.q[3]) - 1.0f)
                     * 57.295779513f;

    /*
     * 处理 yaw 跨 ±180 的问题，得到连续 yaw 角。
     * 便于小陀螺、云台等需要连续角度累计的功能使用。
     */
    if (QEKF_INS.Yaw - QEKF_INS.YawAngleLast > 180.0f)
    {
        QEKF_INS.YawRoundCount--;
    }
    else if (QEKF_INS.Yaw - QEKF_INS.YawAngleLast < -180.0f)
    {
        QEKF_INS.YawRoundCount++;
    }

    QEKF_INS.YawTotalAngle = 360.0f * QEKF_INS.YawRoundCount + QEKF_INS.Yaw;
    QEKF_INS.YawAngleLast = QEKF_INS.Yaw;

    /* 更新计数，用于低通初始化和调试 */
    QEKF_INS.UpdateCount++;
}

/**
 * @brief F 矩阵右上角线性化 + 协方差渐消 + 零偏方差限幅
 *
 * F 右上角 4x2 表示陀螺零偏对四元数状态的影响。
 * 同时对零偏对应的 P 方差进行渐消和限幅，防止过度收敛或发散。
 */
static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf)
{
    static float q0, q1, q2, q3;
    static float qInvNorm;

    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];

    /* 先验四元数归一化 */
    qInvNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    for (uint8_t i = 0; i < 4; ++i)
    {
        kf->xhatminus_data[i] *= qInvNorm;
    }

    /*
     * F 矩阵右上角 4x2：
     * 表示零偏 bgx/bgy 对四元数预测的影响。
     *
     * 对应位置：
     * F[0][4], F[0][5]
     * F[1][4], F[1][5]
     * F[2][4], F[2][5]
     * F[3][4], F[3][5]
     */
    kf->F_data[4]  =  q1 * QEKF_INS.dt / 2;
    kf->F_data[5]  =  q2 * QEKF_INS.dt / 2;

    kf->F_data[10] = -q0 * QEKF_INS.dt / 2;
    kf->F_data[11] =  q3 * QEKF_INS.dt / 2;

    kf->F_data[16] = -q3 * QEKF_INS.dt / 2;
    kf->F_data[17] = -q0 * QEKF_INS.dt / 2;

    kf->F_data[22] =  q2 * QEKF_INS.dt / 2;
    kf->F_data[23] = -q1 * QEKF_INS.dt / 2;

    /*
     * 渐消滤波：
     * 对零偏对应的协方差除以 lambda，
     * 防止零偏参数过度收敛，保持一定自适应能力。
     */
    kf->P_data[28] /= QEKF_INS.lambda;
    kf->P_data[35] /= QEKF_INS.lambda;

    /* 零偏方差限幅，防止发散 */
    if (kf->P_data[28] > 10000)
    {
        kf->P_data[28] = 10000;
    }
    if (kf->P_data[35] > 10000)
    {
        kf->P_data[35] = 10000;
    }
}

/**
 * @brief 计算观测函数 h(x) 的雅可比矩阵 H
 *
 * 观测量是重力方向，H 为 3x6。
 * 前 4 列对应四元数，后 2 列对应零偏，后两列为 0。
 */
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf)
{
    static float doubleq0, doubleq1, doubleq2, doubleq3;

    doubleq0 = 2 * kf->xhatminus_data[0];
    doubleq1 = 2 * kf->xhatminus_data[1];
    doubleq2 = 2 * kf->xhatminus_data[2];
    doubleq3 = 2 * kf->xhatminus_data[3];

    /* 清空 H 矩阵 */
    memset(kf->H_data, 0, sizeof_float * kf->zSize * kf->xhatSize);

    /*
     * H 矩阵 3x6：
     * 第 0 行：预测重力 x 分量对四元数的偏导
     * 第 1 行：预测重力 y 分量对四元数的偏导
     * 第 2 行：预测重力 z 分量对四元数的偏导
     * 后两列对应零偏，因为零偏不直接进入观测函数，所以为 0。
     */
    kf->H_data[0] = -doubleq2;
    kf->H_data[1] =  doubleq3;
    kf->H_data[2] = -doubleq0;
    kf->H_data[3] =  doubleq1;

    kf->H_data[6] =  doubleq1;
    kf->H_data[7] =  doubleq0;
    kf->H_data[8] =  doubleq3;
    kf->H_data[9] =  doubleq2;

    kf->H_data[12] =  doubleq0;
    kf->H_data[13] = -doubleq1;
    kf->H_data[14] = -doubleq2;
    kf->H_data[15] =  doubleq3;
}

/**
 * @brief 自定义后验更新
 *
 * 主要功能：
 * 1. 计算卡尔曼增益 K
 * 2. 计算残差 z - h(xhat-)
 * 3. 卡方检验判断加速度观测是否可信
 * 4. 自适应增益缩放
 * 5. 更新状态，但 yaw 不修正
 * 6. 零偏修正限幅
 */
static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf)
{
    static float q0, q1, q2, q3;

    /* HT = H^T */
    kf->MatStatus = Matrix_Transpose(&kf->H, &kf->HT);

    /* temp_matrix = H * Pminus */
    kf->temp_matrix.numRows = kf->H.numRows;
    kf->temp_matrix.numCols = kf->Pminus.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->H, &kf->Pminus, &kf->temp_matrix);

    /* temp_matrix1 = H * Pminus * HT */
    kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
    kf->temp_matrix1.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->HT, &kf->temp_matrix1);

    /* S = H * Pminus * HT + R */
    kf->S.numRows = kf->R.numRows;
    kf->S.numCols = kf->R.numCols;
    kf->MatStatus = Matrix_Add(&kf->temp_matrix1, &kf->R, &kf->S);

    /* temp_matrix1 = inv(S) */
    kf->MatStatus = Matrix_Inverse(&kf->S, &kf->temp_matrix1);

    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];

    /*
     * 计算由先验四元数预测的重力方向 h(xhat-)。
     * 这是机体坐标系下重力方向的理论值。
     */
    kf->temp_vector.numRows = kf->H.numRows;
    kf->temp_vector.numCols = 1;

    kf->temp_vector_data[0] = 2 * (q1 * q3 - q0 * q2);
    kf->temp_vector_data[1] = 2 * (q0 * q1 + q2 * q3);
    kf->temp_vector_data[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    /*
     * 计算预测重力方向与三轴夹角。
     * 后续用于缩放零偏对应增益：
     * 某轴夹角越小，说明该轴观测越可靠，对应零偏修正权重越大。
     */
    for (uint8_t i = 0; i < 3; ++i)
    {
        QEKF_INS.OrientationCosine[i] = acosf(fabsf(kf->temp_vector_data[i]));
    }

    /*
     * 残差：
     * temp_vector1 = z - h(xhat-)
     * 即实测重力方向与预测重力方向之差。
     */
    kf->temp_vector1.numRows = kf->z.numRows;
    kf->temp_vector1.numCols = 1;
    kf->MatStatus = Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1);

    /*
     * 卡方检验：
     * 统计量 rk = 残差^T * inv(S) * 残差
     */
    kf->temp_matrix.numRows = kf->temp_vector1.numRows;
    kf->temp_matrix.numCols = 1;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix1, &kf->temp_vector1, &kf->temp_matrix);

    kf->temp_vector.numRows = 1;
    kf->temp_vector.numCols = kf->temp_vector1.numRows;
    kf->MatStatus = Matrix_Transpose(&kf->temp_vector1, &kf->temp_vector);

    kf->MatStatus = Matrix_Multiply(&kf->temp_vector, &kf->temp_matrix, &QEKF_INS.ChiSquare);

    /*
     * 如果残差很小，说明滤波器已经收敛。
     */
    if (QEKF_INS.ChiSquare_Data[0] < 0.5f * QEKF_INS.ChiSquareTestThreshold)
    {
        QEKF_INS.ConvergeFlag = 1;
    }

    /*
     * 如果残差超过阈值，但之前已经收敛：
     *  - 载体稳定时连续失败超过 50 次，认为滤波器发散，恢复 P 更新；
     *  - 否则认为加速度观测暂不可信，仅做预测，跳过观测更新。
     */
    if (QEKF_INS.ChiSquare_Data[0] > QEKF_INS.ChiSquareTestThreshold && QEKF_INS.ConvergeFlag)
    {
        if (QEKF_INS.StableFlag)
        {
            QEKF_INS.ErrorCount++;
        }
        else
        {
            QEKF_INS.ErrorCount = 0;
        }

        if (QEKF_INS.ErrorCount > 50)
        {
            /* 认为滤波器发散，允许后续正常更新 */
            QEKF_INS.ConvergeFlag = 0;
            kf->SkipEq5 = FALSE;
        }
        else
        {
            /*
             * 残差未通过卡方检验：
             * xhat(k) = xhat'(k)
             * P(k)    = P'(k)
             * 跳过 P 更新。
             */
            memcpy(kf->xhat_data, kf->xhatminus_data, sizeof_float * kf->xhatSize);
            memcpy(kf->P_data, kf->Pminus_data, sizeof_float * kf->xhatSize * kf->xhatSize);

            kf->SkipEq5 = TRUE;
            return;
        }
    }
    else
    {
        /*
         * 自适应增益：
         * 残差越小，增益越大；
         * 残差越大，越相信预测值，降低观测权重。
         */
        if (QEKF_INS.ChiSquare_Data[0] > 0.1f * QEKF_INS.ChiSquareTestThreshold
            && QEKF_INS.ConvergeFlag)
        {
            QEKF_INS.AdaptiveGainScale =
                (QEKF_INS.ChiSquareTestThreshold - QEKF_INS.ChiSquare_Data[0])
                / (0.9f * QEKF_INS.ChiSquareTestThreshold);
        }
        else
        {
            QEKF_INS.AdaptiveGainScale = 1;
        }

        QEKF_INS.ErrorCount = 0;
        kf->SkipEq5 = FALSE;
    }

    /*
     * 计算卡尔曼增益：
     * K = Pminus * HT * inv(H * Pminus * HT + R)
     */
    kf->temp_matrix.numRows = kf->Pminus.numRows;
    kf->temp_matrix.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->temp_matrix);

    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);

    /* 应用自适应增益缩放 */
    for (uint8_t i = 0; i < kf->K.numRows * kf->K.numCols; ++i)
    {
        kf->K_data[i] *= QEKF_INS.AdaptiveGainScale;
    }

    /*
     * 对零偏对应增益进行方向夹角缩放：
     * 某轴方向夹角越小，该轴观测越可靠，零偏修正越强。
     */
    for (uint8_t i = 4; i < 6; ++i)
    {
        for (uint8_t j = 0; j < 3; ++j)
        {
            kf->K_data[i * 3 + j] *= QEKF_INS.OrientationCosine[i - 4] / 1.5707963f;
        }
    }

    /* temp_vector = K * (z - h(xhat-)) */
    kf->temp_vector.numRows = kf->K.numRows;
    kf->temp_vector.numCols = 1;
    kf->MatStatus = Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector);

    /*
     * 零偏修正限幅：
     * 正常情况下陀螺零偏不会突变太大，
     * 限制每拍修正量，防止异常观测导致零偏跳变。
     */
    if (QEKF_INS.ConvergeFlag)
    {
        for (uint8_t i = 4; i < 6; ++i)
        {
            if (kf->temp_vector.pData[i] > 1e-2f * QEKF_INS.dt)
            {
                kf->temp_vector.pData[i] = 1e-2f * QEKF_INS.dt;
            }
            if (kf->temp_vector.pData[i] < -1e-2f * QEKF_INS.dt)
            {
                kf->temp_vector.pData[i] = -1e-2f * QEKF_INS.dt;
            }
        }
    }

    /*
     * 不修正 yaw 轴。
     * 因为加速度计无法观测绕重力方向的旋转，
     * 所以四元数第 3 个分量的修正量置 0。
     */
    kf->temp_vector.pData[3] = 0;

    /* xhat = xhatminus + K * 残差 */
    kf->MatStatus = Matrix_Add(&kf->xhatminus, &kf->temp_vector, &kf->xhat);
}

/**
 * @brief 观测环节，保存部分矩阵用于调试或外部观察
 */
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf)
{
    memcpy(IMU_QuaternionEKF_P, kf->P_data, sizeof(IMU_QuaternionEKF_P));
    memcpy(IMU_QuaternionEKF_K, kf->K_data, sizeof(IMU_QuaternionEKF_K));
    memcpy(IMU_QuaternionEKF_H, kf->H_data, sizeof(IMU_QuaternionEKF_H));
}

/**
 * @brief 快速逆平方根
 *
 * 使用魔数近似 + 一次牛顿迭代，
 * 速度比 1/sqrtf(x) 快，但精度略低。
 */
static float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;

    i = 0x5f375a86 - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));

    return y;
}