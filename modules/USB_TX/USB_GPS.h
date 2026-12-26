#ifndef BASIC_FRAMEWORKSB_2026_USB_GPS_H
#define BASIC_FRAMEWORKSB_2026_USB_GPS_H

#include <stdint.h>

#ifdef __cplusplus

extern "C" {

#endif
    /*******哨兵 USB CDC 上下位机通信，协议 V4.1.0********/
/* 位域按协议 bit0 到 bit7 的顺序声明；当前 STM32 ARM-GCC 目标下，
 * 第一个位域占最低有效位。普通字段按文档 data 顺序排列。 */

#define USB_GPS_PACKET_HEAD       0x55u // 所有控制帧和反馈帧的固定帧头
#define USB_GPS_RX_BUFFER_SIZE    2048u // 接收环形缓存大小，保留一字节区分空与满
#define USB_GPS_MAX_RECV_SIZE     17u   // 接收缓存容量；V4.1.0 最长有效帧为 16 字节
#define USB_GPS_MAX_SEND_SIZE     39u   // 当前反馈协议中最长帧的总字节数

// 协议命令编号，发送和接收共用类型定义
typedef enum {
    USB_GPS_CMD_GIMBAL_CTRL  = 0x10,  // 100Hz，17 字节
    USB_GPS_CMD_CHASSIS_CTRL = 0x11,  // 100Hz，16 字节
    USB_GPS_CMD_MATCH_CTRL   = 0x12,  // 10Hz，6 字节，协议暂未启用
    USB_GPS_DATA_REAL_TIME   = 0x60,  // 400Hz，39 字节
    USB_GPS_DATA_NON_REAL    = 0x61,  // 100Hz，9 字节
    USB_GPS_DATA_MATCH       = 0x62,  // 10Hz，8 字节
    USB_GPS_DATA_RADAR       = 0x63,   // 1Hz，9 字节
    USB_GPS_DATA_REMOTE      = 0x64  // 遥控器反馈，4 字节
} USB_GPS_FrameType_e;
// 帧类型枚举，仅用于代码，不直接序列化枚举大小

// 云台工作模式
typedef enum {
    USB_GPS_GIMBAL_AIM = 0,  // 自瞄，两个浮点数分别表示 yaw 和 pitch
    USB_GPS_GIMBAL_SCAN = 1  // 扫描，两个浮点数分别表示中心角和范围
} USB_GPS_GimbalMode_e;
// 云台模式枚举

// 大 yaw 的控制量含义
typedef enum {
    USB_GPS_BIG_YAW_SPEED = 0,  // 控制量为角速度，单位 rad/s
    USB_GPS_BIG_YAW_ANGLE = 1   // 控制量为世界坐标系角度，单位 rad
} USB_GPS_BigYawMode_e;
// 大 yaw 模式枚举

// 底盘运动模式，顺序按 V4.1.0 定义
typedef enum {
    USB_GPS_CHASSIS_FOLLOW = 0,  // 底盘跟随大 yaw 指定角度
    USB_GPS_CHASSIS_SPIN = 1,    // 底盘小陀螺模式
    USB_GPS_CHASSIS_SEPARATE = 2 // 底盘与云台分离
} USB_GPS_ChassisMode_e;
// 底盘模式枚举

// 哨兵机构姿态
typedef enum {
    USB_GPS_POSE_MOVE = 0,    // 移动姿态
    USB_GPS_POSE_ATTACK = 1,  // 攻击姿态
    USB_GPS_POSE_DEFEND = 2   // 防御姿态
} USB_GPS_RobotPose_e;
// 哨兵姿态枚举

/* 仅线上的协议帧使用单字节对齐；枚举不直接放入协议帧。 */
#pragma pack(push, 1)   // 保存原对齐方式，并按一字节对齐协议帧
typedef struct {        // 所有协议帧共用的两字节头部
    uint8_t Header;     // 固定为 0x55
    uint8_t type;       // 一字节帧类型，禁止直接使用编译器枚举大小
} USB_GPS_FrameHeader_s;
// 通用帧头结构

/*  0x10 云台控制帧，按 V4.1.0 data0 bit0~bit7 声明 */
typedef struct {                   // 上位机发送的完整 0x10 云台控制帧
    USB_GPS_FrameHeader_s header;  // 字节 0~1：固定帧头和命令类型
    uint8_t shoot_mode : 1;         // data0 bit0：0 不开火，1 开火
    uint8_t shoot_freq : 5;         // data0 bit1~5：0~30Hz
    uint8_t Dyaw_mode : 1;           // data0 bit6：0 速度控制，1 角度控制
    uint8_t reserved : 1;            // data0 bit7：保留
    float target_Xyaw;               // data1~4：AimYaw，rad
    float Xpitch_range;              // data5~8：AimPitch，rad
    float Dyaw_speed_angle_w;        // data9~12：大 yaw 角速度或世界角度
    uint8_t checksum;              // 最后一字节：之前所有字节相加取低 8 位
} USB_GPS_Recv_10_GimbalCtrl_s;    // 云台接收帧，共 16 字节

/*  0x11 底盘控制帧  */
typedef struct {                   // 上位机发送的完整 0x11 底盘控制帧
    USB_GPS_FrameHeader_s header;  // 字节 0~1：固定帧头和 0x11 类型
    uint8_t chassis_mode : 2;      // data0 bit0~1：跟随、小陀螺、分离
    uint8_t sentinel_pose : 2;     // data0 bit2~3：移动、攻击、防御
    uint8_t reserved : 4;          // data0 bit4~7：保留，不参与控制映射
    float chassis_Dyaw_angle;      // 底盘相对于大 yaw 的跟随角度
    float speed_x;                 // data5~8：X 方向速度，m/s
    float speed_y;                 // data9~12：Y 方向速度，m/s
    uint8_t checksum;              // 最后一字节：SUMCRC 校验和
} USB_GPS_Recv_11_ChassisCtrl_s;   // 底盘接收帧，共 16 字节

/*  0x12 赛事交互帧，仅解析保存，不直接执行购买。 */
typedef struct {                   // 上位机发送的完整 0x12 赛事交互帧
    USB_GPS_FrameHeader_s header;  // 固定帧头和 0x12 类型
    uint8_t buy_ammo : 1;          // data0 bit0：弹丸购买申请标志
    uint8_t reserved : 7;          // data0 bit1~7：保留
    uint16_t ammo_to_buy;          // 待购买总量，不是每帧增量
    uint8_t checksum;              // 最后一字节：SUMCRC 校验和
} USB_GPS_Recv_12_MatchCtrl_s;     // 赛事接收帧，共 6 字节

/*  0x60 实时反馈，data0~35。 */
typedef struct {                     // 下位机反馈的完整 0x60 实时数据帧
    USB_GPS_FrameHeader_s tx_header; // 发送接口自动填写 0x55 和 0x60
    float Xpitch_Dyaw_angle;                     // data0~3：小云台相对于大 yaw 的 pitch，rad
    float Xyaw_Dyaw;                 // data4~7：小云台相对于大 yaw 的 yaw，rad
    float Dyaw_w_angle;                   // data8~11：大 yaw 在世界坐标系的角度，rad
    float offset_angle;              // 底盘相对于大 yaw 的角度，注意编码器方向
    float speed_x;                   // 大 yaw 坐标系
    float speed_y;                   // 大 yaw 坐标系
    float speed_w;                   // world 坐标系 z 轴角速度
    float accel_x;                   // 大 yaw 坐标系，m/s^2
    float accel_y;                   // data32~35：大 yaw 坐标系 Y 轴加速度，m/s^2
    uint8_t checksum;                // 发送接口自动计算 SUMCRC
} USB_GPS_Send_60_RealTime_s;        // 实时反馈帧，共 39 字节

/*  0x61 非实时反馈，data0~5，共 9 字节 */
typedef struct {                     // 下位机反馈的完整 0x61 非实时数据帧
    USB_GPS_FrameHeader_s tx_header; // 发送接口自动填写 0x55 和 0x61
    uint8_t gimbal_mode : 1;         // data0 bit0：云台模式
    uint8_t chassis_mode : 2;        // data0 bit1~2：底盘模式
    uint8_t sentinel_pose : 2;       // data0 bit3~4：哨兵姿态
    uint8_t is_hurt : 1;             // data0 bit5：控制层在 10 帧后清除
    uint8_t reserved : 2;            // data0 bit6~7：保留
    int8_t hurt_angle;               // 原始量化值；协议标注分辨率 1/255 rad
    float bullet_speed;              // 裁判系统反馈弹速，m/s
    uint8_t checksum;                // 发送接口自动计算 SUMCRC，覆盖帧头、类型和 data0~5
} USB_GPS_Send_61_NonRealTime_s;     // 非实时反馈帧，共 9 字节

/*  0x62 赛事反馈 */
typedef struct {                     // 下位机反馈的完整 0x62 赛事数据帧
    USB_GPS_FrameHeader_s tx_header; // 发送接口自动填写 0x55 和 0x62
    uint8_t game_progress : 1;       // data0 bit0：1 比赛进行中，0 未进行
    uint8_t shooter_locked : 1;      // data0 bit1：1 发射机构锁死
    uint8_t rfid_detected : 1;       // data0 bit2：1 检测到 RFID
    uint8_t rfid_type : 3;           // data0 bit3~5：RFID 类型原始值
    uint8_t out_of_battle : 1;       // data0 bit6：1 处于脱战状态
    uint8_t has_exchange_ammo : 1;   // data0 bit7：1 有可兑换发弹量
    uint8_t robot_hp;                // 0~255 映射值，由裁判系统处理层提供
    uint16_t allow_ammo;             // data2~3：可发射弹丸量，低字节先传
    uint8_t shoot_heat_percent;      // data4：枪口热量百分比
    uint8_t checksum;                // 发送接口自动计算 SUMCRC
} USB_GPS_Send_62_MatchStatus_s;     // 赛事反馈帧，共 8 字节

/*  0x63 雷达反馈，data0~5 按双方约定填写  */
typedef struct {
    USB_GPS_FrameHeader_s tx_header;
    uint8_t data[6];
    uint8_t checksum;
} USB_GPS_Send_63_Radar_s;

typedef struct {
    USB_GPS_FrameHeader_s tx_header;

    uint8_t button0 : 1; // 实际 bit0：A，LOW=0，HIGH=1
    uint8_t button1 : 1; // 实际 bit1：B，LOW=0，HIGH=1
    uint8_t button2 : 1; // 实际 bit2：C 在 HIGH 时为 1，其余为 0
    uint8_t button3 : 1; // 实际 bit3：暂未使用
    uint8_t button4 : 1; // 实际 bit4：暂未使用
    uint8_t button5 : 1; // 实际 bit5：暂未使用
    uint8_t button6 : 2; // 实际 bit6~7：A、D 同时 HIGH 为 1，否则为 0
    uint8_t checksum;
    } USB_GPS_Send_64_Remote_s;

#pragma pack(pop)                    // 恢复原来的对齐方式，避免影响后续业务结构体

/* 解包后的控制数据，使用默认对齐，不依赖现有电机/底盘的枚举 */
typedef struct {                     // 默认对齐的云台控制数据，便于任务访问浮点数
    uint8_t shoot_mode;              // 开火控制，0 不开火、1 开火
    uint8_t bull_freq;               // 连发弹频，协议范围 0~30Hz
    uint8_t gimbal_mode;             // 自瞄或扫描模式，使用 USB_GPS_GimbalMode_e
    uint8_t Dyaw_mode;            // 大 yaw 控制量是角速度还是角度
    struct { // 自瞄模式的两个目标角
        float Xyaw_aim;             // 小 yaw 目标角度，rad
        float Xpitch_aim;                 // pitch 目标角度，rad
    } gimbal_aim;                    // gimbal_mode 为自瞄时读取
    struct { // 扫描模式的中心、范围和高度
        float Xyaw_scan;             // 小 yaw 扫描中心角，rad
        float Xyaw_range;            // 小 yaw 扫描范围，rad
        float Xpitch_range;            // pitch 目标角度，rad
        uint8_t Xpitch_ward;          // pitch 扫描高度，0 低、1 高
    } gimbal_scan; // gimbal_mode 为扫描时读取
    union { // 大 yaw 速度模式和角度模式共用的控制量
        float Dyaw_angle;             // 位控模式的世界坐标系目标角度，rad
        float Dyaw_wz;                // 速控模式的目标角速度，rad/s
    } Dyaw; // 根据 big_yaw_mode 选择对应成员读取
} USB_GPS_GimbalCmd_s;
// 解包后的云台命令

// 默认对齐的底盘控制数据
typedef struct {
    uint8_t chassis_mode;            // 底盘模式，使用 USB_GPS_ChassisMode_e
    uint8_t robot_pose;              // 哨兵姿态，使用 USB_GPS_RobotPose_e
    float follow_gimbal_angle;       // 底盘相对于大 yaw 的跟随角度，rad
    float vx;                        // X 方向目标速度，m/s
    float vy;                        // Y 方向目标速度，m/s
} USB_GPS_ChassisCmd_s;
// 解包后的底盘命令

typedef struct { // 默认对齐的赛事交互数据
    uint8_t is_buy_pill;            // 是否申请购买弹丸
    uint16_t buy_pill;              // 待购买总量，业务层处理累计语义
} USB_GPS_MatchCmd_s;
// 解包后的赛事命令

// 对应参考工程主控命令容器，集中保存最新三类控制数据
typedef struct {
    uint8_t gimbal_id;                // 0 无更新，1 自瞄，2 扫描
    uint8_t chassis_id;               // 0 无更新，1 更新
    uint8_t game_ite_id;              // 0 无更新，1 更新
    USB_GPS_GimbalCmd_s gimbal_cmd;   // 最新有效的云台命令
    USB_GPS_ChassisCmd_s chassis_cmd; // 最新有效的底盘命令
    USB_GPS_MatchCmd_s game_its_cmd;  // 最新有效的赛事交互命令
    uint32_t last_gimbal_rx_ms;       // HAL_GetTick 时间戳，各控制帧单独监测超时
    uint32_t last_chassis_rx_ms;      // 最近一次有效底盘命令的毫秒时间戳
    uint32_t last_match_rx_ms;        // 最近一次有效赛事命令的毫秒时间戳
} USB_GPS_Ctrl_s;
// 应用层通过快照接口读取，不直接访问内部变量

    // 通信诊断信息，初始化时清零
typedef struct {
    uint32_t valid_frames;          // 校验通过并完成解包的控制帧总数
    uint32_t checksum_errors;       // 检测到的 SUMCRC 不匹配次数
    uint32_t unknown_types;         // 帧头之后出现未知命令类型的次数
    uint32_t discarded_bytes;       // 重同步或缓存溢出时丢弃的字节总数
    uint32_t overflow_count;        // 接收环形缓存发生空间不足的次数
} USB_GPS_Statistics_s;
// 通过统计快照接口读取

void USB_GPS_Init(void);            // 初始化协议状态并注册 USB CDC 接收回调

/*  USB 中断只缓存字节；在一个任务中调用此函数完成粘包/拆包解析  */
void USB_GPS_Task(void);            // 消费接收缓存、检查帧头与校验并更新控制数据

/*  其他传输层也可喂入原始 字节；正常 USB CDC 无需手动调用  */
void USB_GPS_Receive(const uint8_t *data, uint16_t length); // 拷贝原始字节，不在中断中解包

/** @brief 原子读取控制数据快照；clear_flags 非零时同时清除三个更新标志。
 *  @note 数据为最后一次有效命令，断线不会自动清零；控制层须检查更新/超时。
 */
// 读取命令快照，可原子清除更新标志
void USB_GPS_GetCtrlData(USB_GPS_Ctrl_s *data, uint8_t clear_flags);
// 读取诊断计数快照
void USB_GPS_GetStatistics(USB_GPS_Statistics_s *statistics);
// 逐字节相加取低 8 位
uint8_t USB_GPS_CalculateChecksum(const uint8_t *data, uint16_t length);

/**
 * @brief 单帧异步发送，自动填写帧头、类型、校验和并清零保留位。
 * @return USBD_OK / USBD_BUSY / USBD_FAIL（由 usbd_def.h 定义）。
 * @note 输入可为局部变量，内部拷贝至持久缓冲；BUSY 时不会覆盖在途数据，
 *       调用方按 400/100/10/1Hz 调度并处理重试。不得在其他模块并发直发 CDC。
 */
// 发送 0x60 实时反馈
uint8_t USB_GPS_SendRealTime(const USB_GPS_Send_60_RealTime_s *data);
// 发送 0x61 非实时反馈
uint8_t USB_GPS_SendNonRealTime(const USB_GPS_Send_61_NonRealTime_s *data);
// 发送 0x62 赛事反馈
uint8_t USB_GPS_SendMatchStatus(const USB_GPS_Send_62_MatchStatus_s *data);
// 发送 0x63 雷达反馈
uint8_t USB_GPS_SendRadar(const USB_GPS_Send_63_Radar_s *data);
// 发送 0x64 遥控器反馈
uint8_t USB_GPS_SendRemote(const USB_GPS_Send_64_Remote_s *data);

#ifdef __cplusplus
}
#endif

#endif
