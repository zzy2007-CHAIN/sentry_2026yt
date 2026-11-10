    // 文件创建者信息：由 LENOVO 创建于 2026/9/7
// 文件用途：卡尔曼滤波器头文件
#ifndef BASIC_FRAMEWORKSB_2026_KALMAN_FILTER_H  // 防止头文件被重复包含
#define BASIC_FRAMEWORKSB_2026_KALMAN_FILTER_H  // 定义头文件包含标志

#include "arm_math.h"  // 包含 ARM CMSIS-DSP 数学库，提供矩阵运算函数
#include "stdint.h"    // 包含标准整数类型定义，如 uint8_t、int8_t
#include "stdlib.h"    // 包含标准库函数，如 malloc

#ifndef user_malloc  // 如果未定义 user_malloc 宏
#ifdef _CMSIS_OS_H   // 如果使用的是 CMSIS-OS 环境
#define user_malloc pvPortMalloc  // 则用 FreeRTOS 的 pvPortMalloc 作为内存分配函数
#else
#define user_malloc malloc  // 否则使用标准 C 库的 malloc
#endif
#endif

// 若运算速度不够，可以使用 q31 代替 f32，但是精度会降低
#define mat arm_matrix_instance_f32  // 将 mat 定义为 CMSIS-DSP 的浮点矩阵结构体类型
#define Matrix_Init arm_mat_init_f32  // 将 Matrix_Init 定义为浮点矩阵初始化函数
#define Matrix_Add arm_mat_add_f32  // 将 Matrix_Add 定义为浮点矩阵加法函数
#define Matrix_Subtract arm_mat_sub_f32  // 将 Matrix_Subtract 定义为浮点矩阵减法函数
#define Matrix_Multiply arm_mat_mult_f32  // 将 Matrix_Multiply 定义为浮点矩阵乘法函数
#define Matrix_Transpose arm_mat_trans_f32  // 将 Matrix_Transpose 定义为浮点矩阵转置函数
#define Matrix_Inverse arm_mat_inverse_f32  // 将 Matrix_Inverse 定义为浮点矩阵求逆函数

typedef struct kf_t  // 定义卡尔曼滤波器结构体类型 kf_t
{
    float *FilteredValue;  // 指向滤波后的状态估计值数组
    float *MeasuredVector;  // 指向量测向量数组，由传感器回调函数写入
    float *ControlVector;  // 指向控制向量数组，由控制回调函数写入

    uint8_t xhatSize;  // 状态向量维度
    uint8_t uSize;  // 控制向量维度
    uint8_t zSize;  // 量测向量维度

    uint8_t UseAutoAdjustment;  // 是否启用自动调整 H、R、K 的维数和数值
    uint8_t MeasurementValidNum;  // 当前有效的量测数量

    uint8_t *MeasurementMap;      // 量测与状态的关系：每个量测对应哪个状态分量
    float *MeasurementDegree;     // 测量值对应 H 矩阵元素值：每个量测在 H 中的系数
    float *MatR_DiagonalElements; // 量测方差：R 矩阵对角线元素
    float *StateMinVariance;      // 最小方差：避免协方差矩阵 P 过度收敛
    uint8_t *temp;  // 临时数组，用于记录有效量测的原始索引

    // 配合用户定义函数使用，作为标志位用于判断是否要跳过标准 KF 中五个环节中的任意一个
    uint8_t SkipEq1, SkipEq2, SkipEq3, SkipEq4, SkipEq5;  // 跳过标志：1 表示跳过对应公式

    // 矩阵结构 mat 的定义：行数、列数和数据指针
    mat xhat;      // 后验状态估计 x(k|k)
    mat xhatminus; // 先验状态估计 x(k|k-1)
    mat u;         // 控制向量 u
    mat z;         // 量测向量 z
    mat P;         // 后验协方差矩阵 P(k|k)
    mat Pminus;    // 先验协方差矩阵 P(k|k-1)
    mat F, FT;     // 状态转移矩阵 F 及其转置 FT
    mat B;         // 控制矩阵 B
    mat H, HT;     // 量测矩阵 H 及其转置 HT
    mat Q;         // 过程噪声协方差矩阵 Q
    mat R;         // 量测噪声协方差矩阵 R
    mat K;         // 卡尔曼增益 K
    mat S, temp_matrix, temp_matrix1, temp_vector, temp_vector1;  // 中间计算用矩阵和向量

    int8_t MatStatus;  // 矩阵运算状态返回值

    // 用户定义函数，可以替换或扩展基准 KF 的功能
    void (*User_Func0_f)(struct kf_t *kf);  // 用户函数 0：量测获取后调用
    void (*User_Func1_f)(struct kf_t *kf);  // 用户函数 1：先验状态估计后调用
    void (*User_Func2_f)(struct kf_t *kf);  // 用户函数 2：先验协方差估计后调用
    void (*User_Func3_f)(struct kf_t *kf);  // 用户函数 3：计算卡尔曼增益后调用
    void (*User_Func4_f)(struct kf_t *kf);  // 用户函数 4：状态更新后调用
    void (*User_Func5_f)(struct kf_t *kf);  // 用户函数 5：后处理调用
    void (*User_Func6_f)(struct kf_t *kf);  // 用户函数 6：最终输出前调用

    // 矩阵存储空间指针
    float *xhat_data, *xhatminus_data;  // xhat 和 xhatminus 的数据存储区
    float *u_data;  // 控制向量 u 的数据存储区
    float *z_data;  // 量测向量 z 的数据存储区
    float *P_data, *Pminus_data;  // P 和 Pminus 的数据存储区
    float *F_data, *FT_data;  // F 和 FT 的数据存储区
    float *B_data;  // B 的数据存储区
    float *H_data, *HT_data;  // H 和 HT 的数据存储区
    float *Q_data;  // Q 的数据存储区
    float *R_data;  // R 的数据存储区
    float *K_data;  // K 的数据存储区
    float *S_data, *temp_matrix_data, *temp_matrix_data1, *temp_vector_data, *temp_vector_data1;  // 中间矩阵和向量的数据存储区
} KalmanFilter_t;  // 结构体类型定义结束

/*
 * Kalman_Filter.c 为 C 文件，导出未修饰符号；
 * C++ 侧包含本头文件时需按 C 链接规则声明，否则链接期会报 undefined reference。
 * 必须放在 #include 之后，避免把 arm_math.h / stdlib.h 拉进 C 链接块。
 */
#ifdef __cplusplus
extern "C" {
#endif

extern uint16_t sizeof_float, sizeof_double;  // 声明全局变量：float 和 double 的字节大小
// 初始化卡尔曼滤波器，设置维数并分配内存
void Kalman_Filter_Init(KalmanFilter_t *kf, uint8_t xhatSize, uint8_t uSize, uint8_t zSize);
// 获取量测信息，并根据需要调整 H、R、K
void Kalman_Filter_Measure(KalmanFilter_t *kf);
// 先验状态估计：xhatminus = F*xhat + B*u
void Kalman_Filter_xhatMinusUpdate(KalmanFilter_t *kf);
// 先验协方差估计：Pminus = F*P*FT + Q
void Kalman_Filter_PminusUpdate(KalmanFilter_t *kf);
// 计算卡尔曼增益 K
void Kalman_Filter_SetK(KalmanFilter_t *kf);
// 后验状态更新：xhat = xhatminus + K*(z - H*xhatminus)
void Kalman_Filter_xhatUpdate(KalmanFilter_t *kf);
// 后验协方差更新：P = Pminus - K*H*Pminus
void Kalman_Filter_P_Update(KalmanFilter_t *kf);
// 执行一次完整的卡尔曼滤波更新，返回滤波值
float *Kalman_Filter_Update(KalmanFilter_t *kf);

#ifdef __cplusplus
}
#endif

#endif // BASIC_FRAMEWORKSB_2026_KALMAN_FILTER_H  // 头文件包含标志结束