#ifndef BASIC_FRAMEWORKSB_2026_USB_GPS_H // 防止头文件重复包含
#define BASIC_FRAMEWORKSB_2026_USB_GPS_H // 定义本模块的头文件保护宏

#include <stdint.h> // 提供固定宽度整型，确保协议字段字节数明确

#ifdef __cplusplus // 兼容当前工程中的 C++ 任务和应用代码
extern "C" { // 使用 C 链接，便于 C++ 调用本模块的 C 接口
#endif // C++ 链接声明起始部分结束

/**
 * @brief 哨兵 USB CDC 上下位机通信，协议 V3.7.1。
 * @note 沿用 master_machine 的“协议帧 + 控制数据 + 更新标志”结构。
 *       STM32 小端、IEEE754 float32；角度 rad，角速度 rad/s，速度 m/s。
 *       SUMCRC 为帧头、类型和数据的逐字节和的低 8 位，不是 CRC8。
 *       按用户提供的参考代码约定，字节内字段按文档表格自高位向低位排列。
 *       GCC 位域按低位向高位分配，因此声明顺序与文档字段顺序相反。
 *       以下 bit 注释使用数值位编号：bit0 为最低位、bit7 为最高位。
 *       Init 在启动 USB 前调用一次，Task 在单个任务中周期调用。
 *       Init 独占 CDC 回调；与 VOFA 等共用 CDC 时需由应用层统一分配。
 * @par 接入方式
 *       RobotInit 中初始化，默认任务周期解析。
 *       应用层声明 USB_GPS_Ctrl_s cmd，再调用 USB_GPS_GetCtrlData(&cmd, 1)。
 *       cmd.gimbal_id 为 1/2 表示新的自瞄/扫描命令，chassis_id 为 1 表示底盘更新。
 *       反馈结构体先清零，再填入真实测量值，调用对应 Send 接口即可自动封包。
 *       发送状态宏 USBD_OK/USBD_BUSY/USBD_FAIL 可由 usbd_cdc_if.h 引入。
 *       0x63 字段编号存在歧义，原始数据由上位机协议双方约定。
 */
#define USB_GPS_PACKET_HEAD       0x55u // 所有控制帧和反馈帧的固定帧头
#define USB_GPS_RX_BUFFER_SIZE    2048u // 接收环形缓存大小，保留一字节区分空与满
#define USB_GPS_MAX_RECV_SIZE     17u // 当前接收协议中最长帧的总字节数
#define USB_GPS_MAX_SEND_SIZE     40u // 当前反馈协议中最长帧的总字节数

typedef enum { // 协议命令编号，发送和接收共用类型定义
    USB_GPS_CMD_GIMBAL_CTRL  = 0x10,  // 100Hz，17 字节
    USB_GPS_CMD_CHASSIS_CTRL = 0x11,  // 100Hz，17 字节
    USB_GPS_CMD_MATCH_CTRL   = 0x12,  // 10Hz，6 字节，协议暂未启用
    USB_GPS_DATA_REAL_TIME   = 0x60,  // 400Hz，40 字节
    USB_GPS_DATA_NON_REAL    = 0x61,  // 100Hz，9 字节
    USB_GPS_DATA_MATCH       = 0x62,  // 10Hz，8 字节
    USB_GPS_DATA_RADAR       = 0x63   // 1Hz，9 字节
} USB_GPS_FrameType_e; // 帧类型枚举，仅用于代码，不直接序列化枚举大小

typedef enum { // 云台工作模式
    USB_GPS_GIMBAL_AIM = 0, // 自瞄，两个浮点数分别表示 yaw 和 pitch
    USB_GPS_GIMBAL_SCAN = 1 // 扫描，两个浮点数分别表示中心角和范围
} USB_GPS_GimbalMode_e; // 云台模式枚举

typedef enum { // 大 yaw 的控制量含义
    USB_GPS_BIG_YAW_SPEED = 0, // 控制量为角速度，单位 rad/s
    USB_GPS_BIG_YAW_ANGLE = 1 // 控制量为世界坐标系角度，单位 rad
} USB_GPS_BigYawMode_e; // 大 yaw 模式枚举

typedef enum { // 底盘运动模式，顺序按 V3.7.1 定义
    USB_GPS_CHASSIS_FOLLOW = 0, // 底盘跟随大 yaw 指定角度
    USB_GPS_CHASSIS_SPIN = 1, // 底盘小陀螺模式
    USB_GPS_CHASSIS_SEPARATE = 2 // 底盘与云台分离
} USB_GPS_ChassisMode_e; // 底盘模式枚举

typedef enum { // 哨兵机构姿态
    USB_GPS_POSE_MOVE = 0, // 移动姿态
    USB_GPS_POSE_ATTACK = 1, // 攻击姿态
    USB_GPS_POSE_DEFEND = 2 // 防御姿态
} USB_GPS_RobotPose_e; // 哨兵姿态枚举

/* 仅线上的协议帧使用单字节对齐；枚举不直接放入协议帧。 */
#pragma pack(push, 1) // 保存原对齐方式，并按一字节对齐协议帧
typedef struct { // 所有协议帧共用的两字节头部
    uint8_t Header; // 固定为 0x55
    uint8_t type; // 一字节帧类型，禁止直接使用编译器枚举大小
} USB_GPS_FrameHeader_s; // 通用帧头结构

/** @brief 0x10 云台控制帧，位域声明顺序与文档字段顺序相反。 */
typedef struct { // 上位机发送的完整 0x10 云台控制帧
    USB_GPS_FrameHeader_s header; // 字节 0~1：固定帧头和命令类型
    uint8_t big_yaw_mode : 1; // data0 bit0：0 速度控制，1 角度控制
    uint8_t gimbal_mode : 1; // data0 bit1：0 自瞄，1 扫描
    uint8_t burst_freq : 5; // data0 bit2~6：0~20Hz
    uint8_t shoot_mode : 1; // data0 bit7：0 不开火，1 开火
    uint8_t pitch_ward;           // 扫描高度：0 低、1 高
    float target_yaw;             // 自瞄 yaw / 扫描目标角，小 yaw 坐标系
    float pitch_or_range;         // 自瞄 pitch / 扫描范围
    float speed_yaw_w;            // 大 yaw 角速度 / world 坐标系目标角度
    uint8_t checksum; // 最后一字节：之前所有字节相加取低 8 位
} USB_GPS_Recv_10_GimbalCtrl_s; // 云台接收帧，共 17 字节

/** @brief 0x11 底盘控制帧。 */
typedef struct { // 上位机发送的完整 0x11 底盘控制帧
    USB_GPS_FrameHeader_s header; // 固定帧头和 0x11 类型
    uint8_t reserved : 4; // data0 bit0~3：保留，不参与控制映射
    uint8_t sentinel_pose : 2; // data0 bit4~5：移动、攻击、防御
    uint8_t chassis_mode : 2; // data0 bit6~7：跟随、小陀螺、分离
    float base_angle;             // 底盘相对于大 yaw 的跟随角度
    float speed_x; // data5~8：X 方向速度，m/s
    float speed_y; // data9~12：Y 方向速度，m/s
    uint8_t distance_z;           // 升降高度，mm；机构限位由控制层处理
    uint8_t checksum; // 最后一字节：SUMCRC 校验和
} USB_GPS_Recv_11_ChassisCtrl_s; // 底盘接收帧，共 17 字节

/** @brief 0x12 赛事交互帧，仅解析保存，不直接执行购买。 */
typedef struct { // 上位机发送的完整 0x12 赛事交互帧
    USB_GPS_FrameHeader_s header; // 固定帧头和 0x12 类型
    uint8_t reserved : 7; // data0 bit0~6：保留
    uint8_t buy_ammo : 1; // data0 bit7：弹丸购买申请标志
    uint16_t ammo_to_buy;         // 待购买总量，不是每帧增量
    uint8_t checksum; // 最后一字节：SUMCRC 校验和
} USB_GPS_Recv_12_MatchCtrl_s; // 赛事接收帧，共 6 字节

/** @brief 0x60 实时反馈，data0~36。 */
typedef struct { // 下位机反馈的完整 0x60 实时数据帧
    USB_GPS_FrameHeader_s tx_header; // 发送接口自动填写 0x55 和 0x60
    float pitch; // data0~3：小云台相对于大 yaw 的 pitch，rad
    float small_yaw; // data4~7：小云台相对于大 yaw 的 yaw，rad
    float big_yaw; // data8~11：大 yaw 在世界坐标系的角度，rad
    float offset_angle;           // 底盘相对于大 yaw 的角度，注意编码器方向
    uint8_t distance_z;           // mm
    float speed_x;                // 大 yaw 坐标系
    float speed_y;                // 大 yaw 坐标系
    float speed_w;                // world 坐标系 z 轴角速度
    float accel_x;                // 大 yaw 坐标系，m/s^2
    float accel_y; // data33~36：大 yaw 坐标系 Y 轴加速度，m/s^2
    uint8_t checksum; // 发送接口自动计算 SUMCRC
} USB_GPS_Send_60_RealTime_s; // 实时反馈帧，共 40 字节

/** @brief 0x61 非实时反馈，data0~5，共 9 字节。 */
typedef struct { // 下位机反馈的完整 0x61 非实时数据帧
    USB_GPS_FrameHeader_s tx_header; // 发送接口自动填写 0x55 和 0x61
    uint8_t reserved : 2; // data0 bit0~1：发送时自动清零
    uint8_t is_hurt : 1; // data0 bit2：控制层在 10 帧后清除
    uint8_t sentinel_pose : 2; // data0 bit3~4：哨兵姿态
    uint8_t chassis_mode : 2; // data0 bit5~6：底盘模式
    uint8_t gimbal_mode : 1; // data0 bit7：云台模式
    int8_t hurt_angle;            // 原始量化值；协议标注分辨率 1/255 rad
    float bullet_speed;          // 裁判系统反馈弹速，m/s
    uint8_t checksum; // 发送接口自动计算 SUMCRC，仅覆盖 data0~5
} USB_GPS_Send_61_NonRealTime_s; // 非实时反馈帧，共 9 字节

/** @brief 0x62 赛事反馈。 */
typedef struct { // 下位机反馈的完整 0x62 赛事数据帧
    USB_GPS_FrameHeader_s tx_header; // 发送接口自动填写 0x55 和 0x62
    uint8_t has_exchange_ammo : 1; // data0 bit0：1 有可兑换发弹量
    uint8_t out_of_battle : 1; // data0 bit1：1 处于脱战状态
    uint8_t rfid_type : 3; // data0 bit2~4：RFID 类型原始值
    uint8_t rfid_detected : 1; // data0 bit5：1 检测到 RFID
    uint8_t shooter_locked : 1; // data0 bit6：1 发射机构锁死
    uint8_t game_progress : 1; // data0 bit7：1 比赛进行中，0 未进行
    uint8_t robot_hp;             // 0~255 映射值，由裁判系统处理层提供
    uint16_t allow_ammo; // data2~3：可发射弹丸量，低字节先传
    uint8_t shoot_heat_percent; // data4：枪口热量百分比
    uint8_t checksum; // 发送接口自动计算 SUMCRC
} USB_GPS_Send_62_MatchStatus_s; // 赛事反馈帧，共 8 字节

/** @brief 0x63 雷达反馈，data0~5 按双方约定填写。 */
typedef struct {
    USB_GPS_FrameHeader_s tx_header;
    uint8_t data[6];
    uint8_t checksum;
} USB_GPS_Send_63_Radar_s;

#pragma pack(pop) // 恢复原来的对齐方式，避免影响后续业务结构体

/* 解包后的控制数据，使用默认对齐，不依赖现有电机/底盘的枚举。 */
typedef struct { // 默认对齐的云台控制数据，便于任务访问浮点数
    uint8_t shoot_mode; // 开火控制，0 不开火、1 开火
    uint8_t bull_freq; // 连发弹频，协议范围 0~20Hz
    uint8_t gimbal_mode; // 自瞄或扫描模式，使用 USB_GPS_GimbalMode_e
    uint8_t big_yaw_mode; // 大 yaw 控制量是角速度还是角度
    struct { // 自瞄模式的两个目标角
        float small_yaw; // 小 yaw 目标角度，rad
        float pitch; // pitch 目标角度，rad
    } gimbal_aim; // gimbal_mode 为自瞄时读取
    struct { // 扫描模式的中心、范围和高度
        float small_yaw; // 小 yaw 扫描中心角，rad
        float small_yaw_range; // 小 yaw 扫描范围，rad
        uint8_t pitch_ward; // pitch 扫描高度，0 低、1 高
    } gimbal_scan; // gimbal_mode 为扫描时读取
    union { // 大 yaw 速度模式和角度模式共用的控制量
        float yaw_angle; // 位控模式的世界坐标系目标角度，rad
        float yaw_wz; // 速控模式的目标角速度，rad/s
    } big_yaw; // 根据 big_yaw_mode 选择对应成员读取
} USB_GPS_GimbalCmd_s; // 解包后的云台命令

typedef struct { // 默认对齐的底盘控制数据
    uint8_t chassis_mode; // 底盘模式，使用 USB_GPS_ChassisMode_e
    uint8_t robot_pose; // 哨兵姿态，使用 USB_GPS_RobotPose_e
    float follow_gimbal_angle; // 底盘相对于大 yaw 的跟随角度，rad
    float vx; // X 方向目标速度，m/s
    float vy; // Y 方向目标速度，m/s
    uint8_t distance_z; // 小 yaw 目标升降高度，mm
} USB_GPS_ChassisCmd_s; // 解包后的底盘命令

typedef struct { // 默认对齐的赛事交互数据
    uint8_t is_buy_pill; // 是否申请购买弹丸
    uint16_t buy_pill; // 待购买总量，业务层处理累计语义
} USB_GPS_MatchCmd_s; // 解包后的赛事命令

typedef struct { // 对应参考工程主控命令容器，集中保存最新三类控制数据
    uint8_t gimbal_id;            // 0 无更新，1 自瞄，2 扫描
    uint8_t chassis_id;           // 0 无更新，1 更新
    uint8_t game_ite_id;          // 0 无更新，1 更新
    USB_GPS_GimbalCmd_s gimbal_cmd; // 最新有效的云台命令
    USB_GPS_ChassisCmd_s chassis_cmd; // 最新有效的底盘命令
    USB_GPS_MatchCmd_s game_its_cmd; // 最新有效的赛事交互命令
    uint32_t last_gimbal_rx_ms;  // HAL_GetTick 时间戳，各控制帧单独监测超时
    uint32_t last_chassis_rx_ms; // 最近一次有效底盘命令的毫秒时间戳
    uint32_t last_match_rx_ms; // 最近一次有效赛事命令的毫秒时间戳
} USB_GPS_Ctrl_s; // 应用层通过快照接口读取，不直接访问内部变量

typedef struct { // 通信诊断信息，初始化时清零
    uint32_t valid_frames; // 校验通过并完成解包的控制帧总数
    uint32_t checksum_errors; // 检测到的 SUMCRC 不匹配次数
    uint32_t unknown_types; // 帧头之后出现未知命令类型的次数
    uint32_t discarded_bytes; // 重同步或缓存溢出时丢弃的字节总数
    uint32_t overflow_count; // 接收环形缓存发生空间不足的次数
} USB_GPS_Statistics_s; // 通过统计快照接口读取

void USB_GPS_Init(void); // 初始化协议状态并注册 USB CDC 接收回调
/** @brief USB 中断只缓存字节；在一个任务中调用此函数完成粘包/拆包解析。 */
void USB_GPS_Task(void); // 消费接收缓存、检查帧头与校验并更新控制数据
/** @brief 其他传输层也可喂入原始字节；正常 USB CDC 无需手动调用。 */
void USB_GPS_Receive(const uint8_t *data, uint16_t length); // 拷贝原始字节，不在中断中解包
/** @brief 原子读取控制数据快照；clear_flags 非零时同时清除三个更新标志。
 *  @note 数据为最后一次有效命令，断线不会自动清零；控制层须检查更新/超时。
 */
void USB_GPS_GetCtrlData(USB_GPS_Ctrl_s *data, uint8_t clear_flags); // 读取命令快照，可原子清除更新标志
void USB_GPS_GetStatistics(USB_GPS_Statistics_s *statistics); // 读取诊断计数快照
uint8_t USB_GPS_CalculateChecksum(const uint8_t *data, uint16_t length); // 逐字节相加取低 8 位

/**
 * @brief 单帧异步发送，自动填写帧头、类型、校验和并清零保留位。
 * @return USBD_OK / USBD_BUSY / USBD_FAIL（由 usbd_def.h 定义）。
 * @note 输入可为局部变量，内部拷贝至持久缓冲；BUSY 时不会覆盖在途数据，
 *       调用方按 400/100/10/1Hz 调度并处理重试。不得在其他模块并发直发 CDC。
 */
uint8_t USB_GPS_SendRealTime(const USB_GPS_Send_60_RealTime_s *data); // 发送 0x60 实时反馈，建议 400Hz
uint8_t USB_GPS_SendNonRealTime(const USB_GPS_Send_61_NonRealTime_s *data); // 发送 0x61 非实时反馈，建议 100Hz
uint8_t USB_GPS_SendMatchStatus(const USB_GPS_Send_62_MatchStatus_s *data); // 发送 0x62 赛事反馈，建议 10Hz
uint8_t USB_GPS_SendRadar(const USB_GPS_Send_63_Radar_s *data); // 发送 0x63 雷达反馈，建议 1Hz

#ifdef __cplusplus // 仅 C++ 编译单元需要结束 C 链接范围
} // 结束 extern "C" 声明范围
#endif // C++ 兼容部分结束

#endif // BASIC_FRAMEWORKSB_2026_USB_GPS_H
