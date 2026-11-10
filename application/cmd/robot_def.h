//
// Created by LENOVO on 2026/9/19.
//

#ifndef BASIC_FRAMEWORKSB_2026_ROBOT_DEF_H
#define BASIC_FRAMEWORKSB_2026_ROBOT_DEF_H

/**
 * @file robot_def.h
 * @author NeoZeng neozng1@hnu.edu.cn
 * @author Even
 *
 */

#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"
// #include "master_process.h"
#include "stdint.h"
#include "robot_angle_protocol.h"


/* 开发板类型定义,烧录时注意不要弄错对应功能;修改定义后需要重新编译,只能存在一个定义! */
// #define ONE_BOARD // 单板控制整车
// #define CHASSIS_BOARD //底盘板
#define GIMBAL_BOARD  //云台板

/* 机器人重要参数定义,注意根据不同机器人进行修改,浮点数需要以.0或f结尾,无符号以u结尾 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 6127  // 云台和底盘对齐指向相同方向时的电机编码器值,若对云台有机械改动需要修改4470
#define YAW_ECD_GREATER_THAN_4096 1 // ALIGN_ECD值是否大于4096,是为1,否为0;用于计算云台偏转角度
#define PITCH_HORIZON_ECD 2229      // 云台处于水平位置时编码器值,若对云台有机械改动需要修改
#define PITCH_MAX_ANGLE 2826           // 云台竖直方向最大角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)，注意这里是pitch最低的角度
#define PITCH_MIN_ANGLE 1543           // 云台竖直方向最小角度 (注意反馈如果是陀螺仪，则填写陀螺仪的角度)
// 发射参数
#define ONE_BULLET_DELTA_ANGLE 41    // 发射一发弹丸拨盘转动的距离,由机械设计图纸给出
#define REDUCTION_RATIO_LOADER 36.0f // 2006拨盘电机的减速比,英雄需要修改为3508的19.0f
#define NUM_PER_CIRCLE 9            // 拨盘一圈的装载量
#define DPS (60 * REDUCTION_RATIO_LOADER * 2.5f / 360)    //（度/秒）对应的rpm转速，与拨弹盘机械结构有关
#define PPS (60 * REDUCTION_RATIO_LOADER * 2.5f / 9)      //（颗/秒）对应的rpm转速，与拨弹盘机械结构有关
// 机器人底盘修改的参数,单位为m(米)
#define CENTER_GIMBAL_OFFSET_X 0    // 云台旋转中心距底盘几何中心的距离,前后方向,云台位于正中心时默认设为0
#define CENTER_GIMBAL_OFFSET_Y 0    // 云台旋转中心距底盘几何中心的距离,左右方向,云台位于正中心时默认设为0
#define REDUCTION_RATIO_WHEEL 19.0f // 3519电机减速比,因为编码器量测的是转子的速度而不是输出轴的速度故需进行转换

// 检查是否出现主控板定义冲突,只允许一个开发板定义存在,否则编译会自动报错
#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

#pragma pack(1) // 压缩结构体,取消字节对齐,下面的数据都可能被传输
/* -------------------------基本控制模式和数据类型定义-------------------------*/
/**
 * @brief 这些枚举类型和结构体会作为CMD控制数据和各应用的反馈数据的一部分
 *
 */
// 机器人状态
typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

// 应用状态
typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

// 底盘模式设置
/**
 * @brief 后续考虑修改为云台跟随底盘,而不是让底盘去追云台,云台的惯量比底盘小.
 *
 */
typedef enum
{
    CHASSIS_ZERO_FORCE = 0,    // 电流零输入
    CHASSIS_ROTATE,            // 小陀螺模式
    CHASSIS_FOLLOW_GIMBAL_YAW, // 跟随模式，底盘叠加角度环控制
    CHASSIS_NO_FOLLOW,         // 不跟随，允许全向平移
} chassis_mode_e;

// 云台模式设置
typedef enum
{
    GIMBAL_ZERO_FORCE = 0, // 断电模式
    GIMBAL_GYRO_MODE, // 云台陀螺仪反馈模式,反馈值为陀螺仪pitch,total_yaw_angle,底盘可以为小陀螺和跟随模式
    GIMBAL_VISION, //自瞄模式
    GIMBAL_TIGHTEN // 云台缩紧模式
} gimbal_mode_e;

// 发射模式设置
typedef enum
{
    SHOOT_OFF = 0,//停止发射
    SHOOT_ON,//发射
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0, // 摩擦轮关闭
    FRICTION_ON,      // 摩擦轮开启
} friction_mode_e;


typedef enum {
    LOAD_BURSTFIRE = 0, // 连发
    LOAD_1_BULLET = 1, // 单发
    LOAD_STOP = 2, // 停止发射
    LOAD_REVERSE = 3, // 反转
} loader_mode_e;

typedef enum
{
    SMALL_AMU_22 = 0,
    SMALL_AMU_20 = 1,
    SMALL_AMU_18 = 2,
    SMALL_AMU_15 = 3,

}Bullet_Speed_e;

// 功率限制,从裁判系统获取,是否有必要保留?
typedef struct
{ // 功率控制
    float chassis_power_mx;
    float super_cap_energy;//超级电容剩余能量
} Chassis_Power_Data_s;

/* ----------------CMD应用发布的控制数据,应当由gimbal/chassis/shoot订阅---------------- */
/**
 * @brief 对于双板情况,遥控器和pc在云台,裁判系统在底盘
 *
 */
// cmd发布的底盘控制数据,由chassis订阅
typedef struct
{
    // 控制部分
    int16_t vy; // 横移方向速度,单位为mm/s
    int16_t vx; // 前进方向速度,单位为mm/s
    int16_t wz; // 旋转速度，放大一百倍,单位为rad/s
    int16_t offset_angle; // 云台编码器相对底盘正前方的偏角，单位 0.01°。
    uint8_t chassis_mode; // 底盘模式，0为电流零输入，1为小陀螺模式，2为跟随模式，3为底盘独立控制模式

    uint8_t gimbal_mode: 2; ///< 云台模式,供底盘判断是否需要进行跟随等控制
    uint8_t UI_reset: 1; ///< UI重置标志,供底盘判断是否需要进行UI重置等控制
    uint8_t friction_mode: 1; ///< 摩擦轮启停
    uint8_t loader_mode: 2; ///< 拨盘模式，0连发，1,单发，2停止发射，3反转
    uint8_t distance_status: 1; ///< 目标距离状态
    uint8_t is_find_enemy: 1; ///< 视觉是否找到目标
    uint8_t superpower_flag: 1; ///< 是否开启加速
    uint8_t aimbot_mode: 2; ///<自瞄模式,0为常规自瞄，1为前哨站自瞄，2为能量机关自瞄
    uint8_t reset_flag: 1; ///< 是否复位，1为复位，0为不复位
    uint8_t aim_online_state : 1; ///< 视觉自瞄在线状态,供底盘判断是否需要进行跟随等控制
    uint8_t block_flag: 2; ///< 云台卡死状态，0为正常，1为Pitch_up卡死，2为Pitch_down卡死，3为Yaw卡死
    uint8_t bullet_speed: 5; ///< 发射速度,单位为m/s

} Chassis_Ctrl_Cmd_s;

// cmd发布的云台控制数据,由gimbal订阅
typedef struct
{ // 云台角度控制
    float yaw;
    float pitch;
    float chassis_rotate_wz;

    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

// cmd发布的发射控制数据,由shoot订阅
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    friction_mode_e friction_mode;
    // Bullet_Speed_e bullet_speed; // 弹速枚举
    uint8_t rest_heat; // 剩余枪口热量
    uint8_t cool_heat; // 每秒冷却值
    float shoot_rate; // 连续发射的射频,unit per s,发/秒
    bool fire_enable; // 发射使能标志位
    // bool referee_trust_state; // 裁判系统信任状态
} Shoot_Ctrl_Cmd_s;

/* ----------------gimbal/shoot/chassis发布的反馈数据----------------*/
/**
 * @brief 由cmd订阅,其他应用也可以根据需要获取.
 *
 */

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD) // 非单板的时候底盘还将imu数据回传(若有必要)
     // attitude_t chassis_imu_data;
#endif
    uint16_t rest_heat;           // 枪口热量
    uint16_t shooter_heat_limit; // 枪口热量上限
    uint8_t shooter_barrel_cooling_value; // 枪管冷却值
    uint8_t robot_level; // 机器人等级
    uint8_t reference_online_state; // 参考数据在线状态
    uint8_t robot_color; //机器人颜色
    int16_t rec_vx; // 从裁判系统接收的底盘速度数据,单位mm/s
    int16_t rec_vy; // 从裁判系统接收的底盘速度,单位mm/s
    uint16_t bullet_speed; //弹速，m/s × 1024

} Chassis_Upload_Data_Legacy_s;


typedef struct
{
    // INS_Info_Typedef gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    // code to go here
    // ...
} Shoot_Upload_Data_s;

//速度设置结构体
typedef struct
{
    float vt_set;
    float vt_out;
    float t;
    uint32_t dwt_cnt;
    float del_t;
    float t_set;
} Vt_s;

/* 仅控制本文件中的通信结构体，避免 pack(1) 泄漏到 C++ 类成员。 */
#pragma pack()

#endif //BASIC_FRAMEWORKSB_2026_ROBOT_DEF_H
