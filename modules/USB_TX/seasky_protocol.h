#ifndef __SEASKY_PROTOCOL_H
#define __SEASKY_PROTOCOL_H

#include <stdio.h>
#include <stdint.h>
#include "usart.h"

#define PROTOCOL_CMD_ID 0XA5
#define OFFSET_BYTE 8 // 出数据段外，其他部分所占字节数
#define PACKET_HEAD 0x55

typedef enum {
	CMD_GIMBAL_AUTO_AIM   = 0x10,  // 自瞄模式（16字节）
	CMD_GIMBAL_SCAN       = 0x11,  // 扫描模式（16字节）
	CMD_CHASSIS_FOLLOW    = 0x12,  // 底盘跟随模式（16字节）
	CMD_CHASSIS_SEPARATE  = 0x13,  // 云台分离模式（20字节）
	CMD_FIRE_CONTROL      = 0x14,  // 开火控制（5字节）
	CMD_ENEMY_POSITION    = 0x15,  // 敌方位置（8字节）
	CMD_WAYPOINTS         = 0x16,  // 航点设置（23字节）
	CMD_BUY_AMMO_HP       = 0x17,  // 购买弹药和血量
	CMD_ECHO_CHECK        = 0xAA,  // 回显校验（8字节）
} CMD_Type_t;

typedef enum {
	DATA_CHASSIS_STATE    = 0x60,  // 整车状态（4字节）
	DATA_GIMBAL_POSE      = 0x61,  // 云台位姿（15字节）
	DATA_ODOMETRY         = 0x62,  // 里程计（15字节）
	DATA_GAME_STATE       = 0x63,  // 比赛状态
	DATA_GYRO_ACCEL       = 0x64,  //大Yaw陀螺仪数据
	DATA_ECHO_RESPONSE    = 0xAA,  // 回显响应（11字节）
} DATA_Type_t;

typedef enum {
	GIMBAL_MODE_AUTO_AIM = 0,  // 自瞄模式
	GIMBAL_MODE_SCAN     = 1,  // 扫描模式
} Gimbal_Mode_t;

typedef enum {
	CHASSIS_MODE_FOLLOW  = 0,  // 跟随云台
	CHASSIS_MODE_SEPARATE = 1, // 云台分离
	CHASSIS_MODE_SPIN    = 2,  // 小陀螺模式
} Chassis_Mode_t;

typedef enum {
	FIRE_MODE_AUTO    = 0,  // 连发
	FIRE_MODE_SINGLE  = 1,  // 单发
} Fire_Mode_t;



#pragma pack(1)
//#pragma pack(1)  // 1字节对齐

typedef enum {
	GIMBAL_AIM = 0x10,   //云台自瞄模式命令
	GIMBAL_SKIN = 0x11,  //云台扫描模式命令
	CHASSIS_FS = 0x12,   //底盘控制模式
	CHASSIS_FREE = 0x13, //底盘与云台分离模式，已被融合到0x12中
	SHOOT_CTRL = 0x14,   //发射机构控制帧
	ENEMY_POSITION = 0x15, //敌人位置坐标
	SENTRY_NAVIGATION = 0x16, //哨兵航点和终点
	BUY_PILL_HP = 0x17,	//购买弹丸和血量
} GIMBAL_CMD_Send_s;

//帧头
typedef struct {
	uint8_t Header; //帧头 0x55
	uint8_t type;	//数据类型 对应控制帧命令ID
}Frame_Header_t;

typedef struct {
	uint8_t Header; //帧头 0x55
	DATA_Type_t type; //数据类型 对应控制帧命令ID
}Frame_Header_lc;


/*0x10 云台自瞄模式控制帧*/
typedef struct {
	Frame_Header_t header;	//0x10
	float small_yaw;	//小yaw角度 (-90~90之间)
	float pitch;		//pitch角度 (水平为0°,按照弧度制标准，可以直接将值传给pitch电机即可实现，因为6220上位机调参已将角度转化为弧度)
	uint8_t distance_z;	//升降机构高度
	uint8_t checksum;       // 校验和
} Cmd_AutoAim_t;

/*0x11 云台扫描模式控制帧*/
typedef struct {
	Frame_Header_t header;      // 0x11
	float target_angle;         // 云台扫描目标角度
	float angle_scan;           // 扫描范围(弧度制)
	uint8_t distance_z;         // 升降机构高度
	uint8_t checksum;           // 校验和
} Cmd_Scan_t;

/*0x12 云台跟随模式控制帧*/
typedef struct {
	Frame_Header_t header;      // 0x12
	uint8_t chassis_mode;       // 底盘模式(0:跟随,1:小陀螺,2:分离)
	float delt_angle;	    // 地盘坐标系与云塔斯坐标系的相对偏转角度，此值仅在底盘跟随模式下使用，来实现底盘跟随云台固定角度
	float speed_x;              // X方向速度（m/s）
	float speed_y;              // Y方向速度（m/s）
	uint8_t big_yaw_mode;	    // 大Yaw控制模式，0：速控， 1：位控
	float big_yaw_ctrl_data;    // 0为角速度，1为角度
	uint8_t checksum;           // 校验和
} Cmd_ChassisFollow_t;

/* 0x13: 云台分离模式控制帧,最新协议将此命令与0x12融合了 */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	uint8_t chassis_mode;       // 底盘模式（固定为2）
	float chassis_angle;        // 底盘相对角度
	float speed_x;              // X方向速度（m/s）
	float speed_y;              // Y方向速度（m/s）
	float speed_w;              // Yaw轴角速度（度/s）
	uint8_t checksum;           // 校验和
} Cmd_ChassisSeparate_t_rubish;

/* 0x14: 开火控制帧，包含姿态和超电控制 */
typedef  struct {
	uint8_t Header; //帧头 0x55
	uint8_t type;

	uint8_t reserved2 : 1;  // 保留位，0
	uint8_t robot_pose : 2; // 哨兵姿态(0为防御姿态，1为攻击姿态，2为移动姿态)
	uint8_t super_cap : 1;  // 超级电容开关（0充能，1开启），先不管。超电一般要一直开着
	uint8_t fire_flag : 1;  // 开火标志（0不开火，1开火）
	uint8_t reserved1 : 1;  // 保留位，0
	uint8_t fire_mode : 1;  // 开火模式（0连发，1单发）
	uint8_t friction_mode : 1;  // 摩擦轮启停（1开，0关）

	//} control_byte;
	uint8_t fire_frequency;     // 开火频率
	uint8_t checksum;           // 校验和
}  Cmd_FireControl_t;

/* 0x15: 敌方位置帧 */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	uint8_t enemy_id;           // 敌方ID
	int16_t pos_x;              // X坐标（cm）
	int16_t pos_y;              // Y坐标（cm）
	uint8_t checksum;           // 校验和
} Cmd_EnemyPosition_t;

/* 0x16: 航点设置帧 */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	int16_t terminus_x;           // 终点X坐标
	int16_t terminus_y;           // 终点Y坐标
	int16_t waypoints[4][2];    // 4个航点坐标，每个航点[x, y]
	uint8_t checksum;           // 校验和
} Cmd_Waypoints_t;


/* 0xAA: 回显校验帧（上位机 -> 下位机） */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	uint8_t sumcrc_back[8];     // 各类型校验值
	uint8_t checksum;           // 校验和
} Cmd_EchoCheck_t;

/* 0x60: 整车状态帧（下位机 -> 上位机） */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	struct {
		uint8_t gimbal_mode     : 1;  // 云台模式（0自瞄，1扫描）
		uint8_t chassis_mode    : 2;  // 底盘模式（0跟随，1分离，2小陀螺）
		uint8_t friction_state  : 1;  // 摩擦轮状态（1开，0关）
		uint8_t fire_mode       : 1;  // 开火模式（0连发，1单发）
		uint8_t fire_state      : 1;  // 开火状态（1开火，0不开火）
		uint8_t super_cap_state : 1;  // 超级电容状态（1开启，0充能）
		//uint8_t reserved      : 1;  // 保留
		uint8_t sentinel_mode	: 2;  // 哨兵姿态
		uint8_t hit_flag	: 1;  // 受击标志位: 被击打为1，3帧过后置0
		uint8_t hit_direction	: 3;  // 受击方位: ROS逆时针为正方向，在大yaw坐标系下分为4个区
		uint8_t frames_since_hit: 2;  // 距离上次被击打过去的帧数: 超过3帧就为没有被击打
	} state_byte;
	uint8_t checksum;           // 校验和
} Data_ChassisState_t;

/* 0x61: 云台位姿帧 */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	float yaw;                  // yaw角度
	float pitch;                // pitch角度
	float distance_z;           // z轴高度（毫米）
	uint8_t checksum;           // 校验和
} Data_GimbalPose_t;

/* 0x62: 里程计帧 */
typedef struct {
	Frame_Header_t header;      // 帧头 + 类型
	float v_x;                // X方向里程（米）
	float v_y;                // Y方向里程（米）
	float wz_yaw;                  // yaw角度（度）
	uint8_t checksum;           // 校验和
} Data_Odometry_t;


/**
 * @note 串口协议V3.0
 * @brief 0x10 云台控制帧 (100Hz)
 */
typedef struct
{
	Frame_Header_t header;	      ///<固定帧头

	uint8_t big_yaw_mode : 1;     ///< bit7: 大yaw控制模式
	uint8_t gimbal_mode : 1;      ///< bit7: 云台模式 (0:自瞄模式; 1:扫描模式)
	uint8_t burst_freq : 5;       ///< bit2-6: 连发弹频 (0-20Hz)
	uint8_t shoot_mode : 1;       ///< bit0: 开火控制 (1:开火; 0:不开火)，默认连发不用单发模式

	uint8_t pitch_ward;		///< pitch挡位，0为低，1为中，2为高
	float target_yaw;		///< data2-5: 目标yaw角 / 扫描目标角度 (小yaw, float32)
	float pitch_or_range;		///< data6-9: 目标pitch角 / 扫描目标范围 (小yaw坐标系, float32)
	float speed_yaw_w;		///< 大yaw角度或速度


	uint8_t checksum;           // 校验和

} UCS_Recv_10_GimbalCtrl_s;

/**
 * @brief 0x11 底盘控制帧 (100Hz)
 */
typedef struct
{
	Frame_Header_t header;	      ///<固定帧头

	uint8_t reserved : 4;         ///< bit5-7: 保留
	uint8_t sentinel_pose : 2;    ///< bit2-3: 哨兵姿态控制 (0:移动; 1:攻击; 2:防御)
	uint8_t chassis_mode : 2;     ///< bit0-1: 底盘模式 (0:跟随大yaw; 1:小陀螺; 2:底盘固定角度，底盘分离)

	float base_angle;             ///< data1-4: 底盘角度/跟随角度 (float32)
	float speed_x;                ///< data5-8: X方向速度 (float32)
	float speed_y;                ///< data9-12: Y方向速度 (float32)
	uint8_t distance_z;           ///< data10: 小yaw升高的距离 (0-255mm, uint8)

	uint8_t checksum;           // 校验和

} UCS_Recv_11_ChassisCtrl_s;

/**
 * @brief 0x12 赛事交互帧 (10Hz)
 */
typedef struct
{
	Frame_Header_t header;	      ///<固定帧头


	uint8_t reserved : 7;         ///< bit2-7: 保留
	uint8_t buy_ammo : 1;         ///< bit0: 进行弹丸购买

	uint16_t ammo_to_buy;         ///< data1-2: 弹丸待购买总量 (uint16_t)
	uint8_t checksum;           // 校验和

} UCS_Recv_12_MatchCtrl_Recv_s;


/*******************************串口协议V3.0接收结构体******************************/

/**
 * @brief 0x60 整车实时性数据 (400Hz),不知道多少个字节--9*4 + 1*2 + 2 = 40个字节
 */
typedef struct {

	Frame_Header_t tx_header;	      ///<固定帧头

	float pitch;
	float small_yaw;
	float big_yaw;
	float offset_angle; //注意上层的4310反馈的角度是云台相对于底盘的角度，需要取负值
	uint8_t distance_z;
	float speed_x;
	float speed_y;
	float speed_w;

	float accel_x; //可通过旋转矩阵得到
	float accel_y;

	uint8_t checksum;

} UCS_Send_60_RealTime_s;

/**
 * @brief 0x61 非实时性数据 (100Hz)，9个字节
 */
typedef struct
{
	Frame_Header_t tx_header;    ///<固定帧头

	uint8_t reserved : 2;        ///< bit7: 保留
	uint8_t is_harted : 1;	     ///< bit6: 是否受击,10帧后清除
	uint8_t sentinel_pose : 2;   ///< bit4-5: 哨兵姿态 (0:移动; 1:攻击; 2:防御)
	uint8_t chassis_mode : 2;    ///< bit1-2: 底盘模式
	uint8_t sentry_mode : 1;     ///< bit0: 云台模式 (0:自瞄; 1:扫描)

	int8_t harted_angle;		//受击角度

	float pill_speed;	      ///<裁判系统反馈得到的弹速

	uint8_t checksum;             ///<校验和

} UCS_Send_61_NonRealTime_s;

/**
 * @brief 0x62 赛事交互 (10Hz)，8个字节----4 + 2*2 = 8
 */
typedef struct
{
	Frame_Header_t tx_header;	      ///<固定帧头

	uint8_t is_have_free_pill_in_home : 1;  ///< 补给区是否有存储的弹丸
	uint8_t is_not_being_war : 1;     ///< 是否处于脱战斗状态
	uint8_t rfid_type : 3;       ///< bit3-5: RFID类型
	uint8_t rfid_detected : 1;   ///< bit2: 是否检测到RFID
	uint8_t shooter_locked : 1;  ///< bit1: 发射机构是否锁死 (1:锁死)
	uint8_t game_progress : 1;   ///< bit0: 比赛状态 (1:进行中)

	uint8_t robot_hp;            ///< data1: 机器人血量 (0-255)
	uint16_t allow_pill;         ///< data2-3: 可发射弹丸量 (uint16)
	uint8_t shoot_heat_percent;  ///< data4: 枪口热量百分比
	// uint16_t has_buy_pill_count;  ///<已购买的弹丸总量
	// uint16_t team_coin;	     ///<队伍剩余金币
	// uint16_t team_can_buy_pill;   ///<队伍剩余允许购买的17mm弹丸总量

	uint8_t checksum;           // 校验和

} UCS_Send_62_MatchStatus_s;

/**
 * @brief 0x63 位置数据(1Hz)，12个字节---2 + 3 * 2 = 8
 */
typedef struct {
	Frame_Header_t tx_header;
	int16_t sentry_x;
	int16_t sentry_y;


	uint8_t res : 4;
	uint8_t enemy_area : 3; //自瞄决策点---0为敌方前哨站，1为我方前哨站，2为我方基地
	uint8_t is_outpost_res : 1; //前哨站是否存活

	uint8_t checksum;
} UCS_Send_63_Location_s;


#pragma pack()  // 恢复默认对齐

/* 协议处理句柄 */
typedef struct {
	UART_HandleTypeDef *huart;  // 串口句柄
	uint8_t rx_buffer[256];     // 接收缓冲区
	uint16_t rx_index;          // 接收索引
	uint32_t last_rx_time;      // 最后接收时间
	uint8_t checksum_back[8];   // 校验值备份
} Protocol_Handle_t;

/**********************************************************************************/
typedef struct
{
	struct
	{
		uint8_t sof;
		uint16_t data_length;
		uint8_t crc_check; // 帧头CRC校验
	} header;			   // 数据帧头
	uint16_t cmd_id;	   // 数据ID
	uint16_t frame_tail;   // 帧尾CRC校验
} protocol_rm_struct;

/*更新发送数据帧，并计算发送数据帧长度*/
void get_protocol_send_data(uint16_t send_id,		 // 信号id
							uint16_t flags_register, // 16位寄存器
							float *tx_data,			 // 待发送的float数据
							uint8_t float_length,	 // float的数据长度
							uint8_t *tx_buf,		 // 待发送的数据帧
							uint16_t *tx_buf_len);	 // 待发送的数据帧长度

/*接收数据处理*/
uint16_t get_protocol_info(uint8_t *rx_buf,			 // 接收到的原始数据
						   uint16_t *flags_register, // 接收数据的16位寄存器地址
						   uint8_t *rx_data);			 // 接收的float数据存储地址

//uint8_t CRC8_Check_Sum(uint8_t *pchMessage, uint16_t dwLength);
uint8_t CalculateChecksum(const uint8_t *data, uint8_t len);
#endif
