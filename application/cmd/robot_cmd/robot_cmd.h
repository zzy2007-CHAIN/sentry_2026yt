/**
 * @file robot_cmd.h
 * @brief 函数名、控制缓冲和任务执行顺序。
 * @note
 *       RobotInit 已调用 USB_GPS_Init，本模块不再重复初始化通信。
 *       接入时在 CoomTask 的 robotControlMutexHandle 内，用 RobotCMDTask()
 *       替换 comm.Update()/comm.Send()，仍保留 RobotTask 的 Dyaw::RunControl()。
 *       不能同时运行两个命令入口；所有下列接口也须使用同一把控制锁。
 *
 *       富斯 A/B/C/D 全 HIGH 选择上位机，其余组合按 robot_ctrl 分支处理；
 *       A高/B低/C低/D高急停；A低/B高/D低配合 C低/中控制折叠及小云台。
 */
#ifndef SENTRY_YT2026_ROBOT_CMD_H
#define SENTRY_YT2026_ROBOT_CMD_H

#include "arm_math.h"
#include "i6x_control.hpp"
#include "fold.h"
#include <cstdint>
#include "robot_def.h"
#include "USB_GPS.h"
#include "boost.h"
#include "shoot.h"
// #include "DR16.h" // DR16 暂停使用。
#include "INS_Task.h"
#include "Dyaw.h"
#include "usbd_cdc_if.h"
#include <algorithm>
#include <cmath>
#include <limits>

// 下面的任务/处理函数采用 C 链接，便于由 C/C++ 编写的 RTOS 入口调用。
// extern "C" 不提供互斥；调用时仍须遵守文件开头约定的控制锁。
extern "C" {
void RobotCMDInit(void);       ///< 初始化命令层，重复调用不重复初始化
void RobotNavigationControlStep(void);
void RobotCMDTask(void);       ///< 1ms 周期；扫描增量按实际周期换算
void UCS_CmdHandle(void);      ///< 上位机命令 -> 云台/底盘/功能缓冲
void robot_ctrl(void);         ///< 遥控/上位机切换及测试档位
void GimbalBuff_Handler(void); ///< 云台自瞄/扫描缓冲处理
void ChassisBuff_Handler(void);///< 底盘速度/模式/偏角转换
void Vision_fed_data(void);    ///< 调用 USB_GPS 的 0x60~0x63 发送函数
void ref_energy_handler(void); ///< 本工程可获得的裁判反馈处理
void armor_hart_handler(void); ///< 受击标志清除
void Sentry_adec_Handler(void); ///< 将已确认的实际姿态同步至反馈帧
void Sentry_adec_cmd_Send(void); ///< 500ms 节点开放待购买请求，实际发送由裁判模块负责
}

/**
 * 本工程 robot_def.h 的云台命令没有小 yaw、扫描和升降字段。
 * 在本头文件补齐参考工程的业务输出，不更改其他文件或板间协议。
 * 以下角度保持参考工程的 deg，角速度 deg/s；调用 Dyaw 时统一转 rad。
 */
struct RobotCMD_GimbalCmd_s {
    float Dyaw = 0.0f; ///< 大 yaw 世界角度目标，deg，角度模式有效
    float Xyaw = 0.0f; ///< 小 yaw 最终目标，deg；扫描时已在 CMD 中生成往返轨迹
    float Xpitch = 0.0f; ///< pitch 最终目标，deg；按参考机构约定限位在 [-20, 13.4]
    float Dyaw_wz = 0.0f; ///< 大 yaw 世界角速度目标，deg/s，速度模式有效
    uint8_t gimbal_mode = GIMBAL_ZERO_FORCE; ///< 0 零力，1 世界角度，2 世界角速度
    uint8_t is_enable4310 = 0U; ///< 上层输出许可，仍需满足 Dyaw 零位/在线/姿态有效条件
    uint32_t cmd_cnt = 0U; ///< 任务每周期递增的命令序号，非 USB 协议字段
};

/** 功能板业务指令缓存；它不是 USB/CAN 线上结构体，不可直接当作协议字节发送。 */
struct RobotCMD_FunctionCmd_s {
    shoot_mode_e shoot_mode = SHOOT_OFF;          ///< 发射开关，执行模块还须处理自身热量与电机保护
    friction_mode_e friction_mode = FRICTION_OFF; ///< 摩擦轮开关，与拨弹开关独立
    uint8_t fire_mode = 0U;                       ///< 参考工程默认连发
    float shoot_rate = 0.0f;                      ///< 发/s
    uint8_t bullet_speed = 20U;                   ///< 参考工程发射目标弹速，m/s
    uint8_t isEnable_elevator = 0U;               ///< 0 失能，1 位置控制，2 校准
    uint8_t elevator_height_target = 0U;          ///< mm
    bool fold_requested = false;                  ///< 富斯折叠保持请求；false 时执行层按顺序回零
    float Xyaw_step_rad = 0.0f;                   ///< 本周期小 yaw 手动增量，仅在折叠到位后由执行层消费
    float Xpitch_step_rad = 0.0f;                 ///< 本周期小 pitch 手动增量，仅在折叠到位后由执行层消费
};

/**
 * 折叠与小云台机构复用 fold.cpp 的三轴执行流程；发射模块通过最终命令接口接入。
 * 返回对象由命令层持有，下一次 RobotCMDTask 会更新；读取时持有同一把控制锁。
 * 底盘命令单位是 mm/s、0.01rad/s、0.01deg，与云台命令的 deg/deg/s 不同。
 */
const RobotCMD_GimbalCmd_s& RobotCMDGetGimbalCommand();
const RobotCMD_FunctionCmd_s& RobotCMDGetFunctionCommand();
const Chassis_Ctrl_Cmd_s& RobotCMDGetChassisCommand();
uint8_t RobotCMDGetRequestedPose(); ///< 裁判自主决策姿态：3 移动、1 攻击、2 防御

/**
 * @brief 更新小云台实际反馈，供扫描换向及 0x60 回传使用；同时缓存升降高度。
 * @param Xyaw_deg 小 yaw 电机反馈角，deg，使用参考机构方向；USB 回传时会取反。
 * @param Xpitch_deg pitch 实际角，deg，不是扫描范围或期望角。
 */
void RobotCMDSetGimbalFeedback(float Xyaw_deg, float Xpitch_deg);
/** @brief 更新实际姿态：0 移动、1 攻击、2 防御；与请求接口的裁判编码区分。 */
void RobotCMDSetRobotPose(uint8_t actual_pose);
/** @brief 填入已解析的赛事反馈；500ms 内未更新时会触发对应比赛/发射保护。 */
void RobotCMDSetMatchFeedback(const USB_GPS_Send_62_MatchStatus_s& feedback);
/** @brief 填入双方已约定布局的雷达反馈；帧头和校验仍由 USB_GPS 填写。 */
void RobotCMDSetRadarFeedback(const USB_GPS_Send_63_Radar_s& feedback);
/** @brief 新受击事件；参数是协议 int8 原始量化方向，保持 10 个成功提交的 0x61 帧。 */
void RobotCMDNotifyHit(int8_t raw_hurt_angle);
/**
 * @brief 外部裁判模块取出一次待购买请求；本工程尚无裁判自主决策串口。
 * @param request 返回值为 true 时填入请求；buy_pill 为目标总量，不按每帧累加。
 * @return true 已交出请求，false 表示未到发送节点、没有新目标或控制/在线条件不满足。
 * @note 取出成功后清除待取标志；这里只交付业务请求，不保证裁判系统兑换成功。
 */
bool RobotCMDTakeMatchRequest(USB_GPS_MatchCmd_s& request);

/** 与参考工程同名，便于在 Watch 中观察反馈结构；帧头和校验由 USB_GPS 填写。 */
extern USB_GPS_Send_60_RealTime_s ucs_season_60_fed;
extern USB_GPS_Send_61_NonRealTime_s ucs_normal_61_fed;
extern USB_GPS_Send_62_MatchStatus_s ucs_game_62_fed;
extern USB_GPS_Send_63_Radar_s ucs_location_63_fed;
extern USB_GPS_Send_64_Remote_s ucs_remote_64_fed;

#endif // SENTRY_YT2026_ROBOT_CMD_H
