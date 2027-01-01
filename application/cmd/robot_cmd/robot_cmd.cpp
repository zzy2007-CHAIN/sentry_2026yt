/**
 * @file robot_cmd.cpp
 * @brief cmd_main/robot_cmd.c 的本工程移植版本。
 * @details 静态数据、命令缓冲、函数名、自瞄/扫描、遥控档位和主流程。
 *          只替换不匹配的接口：DR16、USB_GPS、Dyaw、robot_angle，以及单位/枚举。
 *          未接入的功能板、裁判系统通过头文件的输入/输出接口衔接。
 * @note 全文件按大模块自上而下组织（详见各模块顶部的分隔注释）：
 *        1  常量、模式枚举与协议换算     2  数据结构：缓冲/反馈/超时
 *        3  文件级静态状态               4  通用工具函数
 *        5  反馈采集与底盘偏角           6  上位机三通道超时管理
 *        7  命令发布与执行入口           8  四个反馈帧缓存对象
 *        9  初始化                      10  上位机命令解析（三段）
 *       11  云台缓冲处理                12  控制权切换与命令生成
 *       13  底盘缓冲转换                14  安全保护与裁判/赛事逻辑
 *       15  反馈打包与发送调度          16  主任务调度
 *       17  对外接口
 */
#include "robot_cmd.h"

extern modules::InertialSystem::Attitude attitude; // 只声明
using std::abs; // 同时使用整型/浮点型绝对值重载，供摇杆死区和角度判断使用


/* ---------------------------------------------------------------------------
 * 【模块 1】常量、模式枚举与协议换算
 * 说明：协议层用 rad、参考工程内部用 deg，本层中间量统一为 deg，只在 USB 边界换算；
 *       Robot_Mode_e / Ctrl_Mode_e 只在本文件内使用，不外泄到执行层。
 * ------------------------------------------------------------------------- */
namespace {
constexpr float RAD_2_DEGREE = 180.0f / PI; // 协议 rad -> 参考工程内部使用的 deg
constexpr float DEGREE_2_RAD = PI / 180.0f; // 内部 deg -> Dyaw/USB 协议使用的 rad
constexpr uint32_t UC_TIMEOUT_MS = 200U; // 沿用参考工程三路命令的 200ms 超时
constexpr uint8_t GIMBAL_ROTATE_MODE = 2U; // 本工程没有此枚举，仅在 CMD 内表示速控

// 小云台状态：自瞄跟踪、往返扫描、零力；保留参考工程的 SNAK_MODE 拼写。
enum Robot_Mode_e { TRACK_MODE, SNAK_MODE, ZERO_MODE };

// 当前控制源：人工遥控或上位机；选择后保持，直到切换拨杆组合改变控制源。
enum Ctrl_Mode_e { RC_Ctrl, UC_Ctrl };



/* ---------------------------------------------------------------------------
 * 【模块 2】数据结构：云台/底盘中间缓冲、云台反馈、三通道超时状态
 * 说明：gimbal_ctrl_buff 与 chassis_ctrl_buff 存放命令含义，由各自 *_Handler 再翻译成
 *       本工程 CAN/电机单位，两类缓冲不混用；GimbalFeedback 只存测量值。
 * ------------------------------------------------------------------------- */
/** 云台中间缓冲：存储命令含义，随后由 GimbalBuff_Handler 生成最终角度目标。 */
struct Gimbal_Ctrl_buff_s {
    Robot_Mode_e sentry_mode = ZERO_MODE; // 小云台自瞄/扫描/安全状态
    float Xyaw = 0, Xpitch = 0; // 自瞄模式小 yaw、pitch 目标，deg
    float Xyaw_scan = 0, Xyaw_range = 0; // 扫描中心和总摆幅，deg；边界为中心 ± 摆幅/2
    uint8_t Xpitch_ward = 0; // 扫描 pitch 挡位：0 低、1 高
    uint8_t Dyaw_mode = GIMBAL_ZERO_FORCE; // 大 yaw 零力/世界角度/世界角速度
    float Dyaw_angle = 0, Dyaw_wz = 0; // 大 yaw 目标角 deg / 目标角速度 deg/s
};
/** 底盘中间缓冲：保留原始测量偏角与叠加跟随目标后的误差，避免二者混用。 */
struct Chassis_Ctrl_buff_s {
    chassis_mode_e chassis_mode_send = CHASSIS_ZERO_FORCE; // 本工程内部底盘枚举，不等同于 USB 编号
    float advance_angle = 0, offset_angle_original = 0, offset_final = 0; // 跟随目标偏角、编码器测量偏角、合成跟随误差，deg
    float vx = 0, vy = 0, wz = 0; // 沿用参考工程：m/s、圈/s
};
/** 将本工程实际反馈整理成参考工程处理函数所用的字段；这里存储测量值。 */
struct GimbalFeedback {
    float Xyaw = 0, Xpitch = 0, Dyaw_motor_single_round_angle = 0;
    struct {
        float Dyaw = 0,
        DyawTotalAngle = 0;
    } gimbal_imu_data; // IMU 单圈 yaw / 多圈累计 yaw，deg
};
/** 三条上位机通道独立维护状态；一条通道收到数据不会给其他通道续期。 */
struct UCSTimeout {
    bool gimbal_seen = false, chassis_seen = false, match_seen = false; // 命令接收/有效标志，上电未收到时为 false
    bool gimbal_offline = true, chassis_offline = true, match_offline = true; // 由各通道 Online/OfflineHandler 维护
};



/* ---------------------------------------------------------------------------
 * 【模块 3】文件级静态状态
 * 说明：这些对象在任务多次调用之间保留，仅命令层内部可见；外部只能通过文件末尾的
 *       RobotCMDGet* 与 RobotCMDSet* 接口访问，避免绕过急停与超时逻辑。
 * ------------------------------------------------------------------------- */
// 这些文件级 static 对象在任务多次调用之间保留状态，仅供命令层内部访问。
static bool initialized = false; // 防止任务惰性初始化时重复重置状态
static FSi6XConfig::Output rc_data{};
static bool remote_online = false;
static USB_GPS_Ctrl_s vision_data{}; // USB_GPS_GetCtrlData 返回的命令快照，含更新标志和接收时间
static USB_GPS_Ctrl_s* vision_recv_data = &vision_data; // 沿用参考工程的指针访问形式，指向本地快照
static Gimbal_Ctrl_buff_s gimbal_ctrl_buff; // 自瞄、扫描和遥控处理共用的云台中间命令
static GimbalFeedback gimbal_fetch_data; // 小云台反馈由外部填入，大 yaw/IMU 反馈由 FetchFeedback 更新
static Chassis_Ctrl_Cmd_s chassis_cmd_send{}; // 转换为本工程 CAN 单位后的底盘命令
static Chassis_Upload_Data_s chassis_fetch_data{}; // 最近一次在线底盘反馈，包含实际速度和裁判反馈
static Chassis_Ctrl_buff_s chassis_ctrl_buff; // 模式、平移速度、旋转速度和跟随角中间命令
static RobotCMD_GimbalCmd_s gimbal_cmd_send; // 处理扫描、限位后的最终云台命令
static RobotCMD_FunctionCmd_s func_cmd_send; // 发射、摩擦轮、折叠的最终业务命令
static UCSTimeout ucs_timeout; // 云台/底盘/赛事命令的独立在线状态
static modules::InertialSystem::Attitude imu_data{}; // 缓存最近有效 IMU 样本，使用前另外检查样本时间
static Robot_Status_e robot_state = ROBOT_READY; // 整车急停/就绪状态，由 EmergencyHandler 更新
static uint8_t robot_pose = USB_GPS_POSE_MOVE; // 裁判/机构确认的实际姿态，与上位机请求姿态区分
static uint8_t sentry_requested_pose = 3U; // 参考工程裁判自主决策编码：移动为 3
static Ctrl_Mode_e ctrl_mode = UC_Ctrl; // 照搬参考工程：默认上位机
static float cmd_dt = 0.001f; // 实际任务周期，s；用于扫描和角速度积分
static uint32_t last_cmd_tick = 0; // 上一次任务运行时刻，ms
static bool referee_received = false, radar_received = false; // 外部是否提供过对应反馈，决定是否发送 0x62/63
static uint32_t last_referee_tick = 0; // 外部赛事反馈最近更新时间，ms，供比赛门控/失联判断
static uint8_t hurt_frames_left = 0; // 仍需带受击标志发送的 0x61 帧数，USB 忙时不扣减
static USB_GPS_MatchCmd_s sentry_adec_cmd{}; // 当前累计购买目标；buy_pill 不是单帧购买增量
static bool sentry_request_pending = false, sentry_request_ready = false; // 新目标待处理 / 已到 500ms 节点可取走
static uint32_t sentry_last_timer = 0; // 上一次开放购买请求的时间，ms
static float host_world_target = 0; // 实际交给 Dyaw 的世界 yaw 目标，rad
static bool host_world_target_valid = false; // 速控积分起点是否建立，恢复控制时从当前测量重建



/* ---------------------------------------------------------------------------
 * 【模块 4】通用工具：角度归一化、摇杆映射、拨杆校验、限幅宏
 * 说明：全部无副作用，只做量纲与区间换算，供后面的命令处理复用；
 *       拨杆编码含义为 LOW=物理上拨、MID=中挡（仅 C）、HIGH=物理下拨。
 * ------------------------------------------------------------------------- */
/** 将角度折回 [-180, 180]deg，保留等价方向，供跨 ±180deg 的跟随误差使用。 */
static float NormalizeDeg(float angle) { return std::remainder(angle, 360.0f); }

/**
 * 富斯摇杆通道已减去 1024 中位。
 * 使用工程现有的死区、限幅，返回 [-1.0f, 1.0f]。
 */
    static float Rocker(int16_t value)
{
    return I6xControl::Axis(value);
}

    /** 线性映射；调用方保证 in_max != in_min。 */
    static float msp(float x,float in_min,float in_max,float out_min,float out_max)
{
    return (x - in_min) * (out_max - out_min)
           / (in_max - in_min) + out_min;
}

    /** 图中的低：SWITCH_LOW，物理上拨。 */
    static bool switch_is_low(uint8_t s)
{
    return s == FSi6XConfig::SWITCH_LOW;
}

    /** 中挡：仅 C 拨杆具备。 */
    static bool switch_is_mid(uint8_t s)
{
    return s == FSi6XConfig::SWITCH_MID;
}

    /** 图中的高：SWITCH_HIGH，物理下拨。 */
    static bool switch_is_high(uint8_t s)
{
    return s == FSi6XConfig::SWITCH_HIGH;
}

    /** 两挡拨杆只允许 LOW/HIGH；三挡拨杆还允许 MID。 */
    static bool ValidSwitch(uint8_t s, bool three_position)
{
    return switch_is_low(s) ||switch_is_high(s) ||(three_position && switch_is_mid(s));
}

    /** 检查富斯四个拨杆的编码是否合法。 */
    static bool ValidRemoteSwitches(const FSi6XConfig::Output& rc)
{
    const auto& sw = rc.switch_position;

    return ValidSwitch(sw[FSi6XConfig::SWA], false) &&
           ValidSwitch(sw[FSi6XConfig::SWB], false) &&
           ValidSwitch(sw[FSi6XConfig::SWC], true)  &&
           ValidSwitch(sw[FSi6XConfig::SWD], false);
}
// 将值限制在给定闭区间，边界先转换成变量类型；只传入无副作用的普通变量。
#define LIMIT_MIN_MAX(value, low, high) ((value) = std::clamp((value), static_cast<decltype(value)>(low), static_cast<decltype(value)>(high)))


/* ---------------------------------------------------------------------------
 * 【模块 5】反馈采集与底盘偏角
 * 说明：FetchFeedback 只做取数——遥控快照、IMU 原子复制、Dyaw 与 robot_angle 更新、
 *       底盘实际反馈，不初始化电机也不跑闭环；CalcOffsetAngle 取出云台相对底盘的
 *       实测偏角，供底盘坐标变换与跟随误差使用。
 * ------------------------------------------------------------------------- */
/** 只适配本工程反馈来源，不在命令层重复初始化电机或执行电机闭环。 */
// static void FetchFeedback() {
//     const uint32_t now = HAL_GetTick();
//     rc_data = ReceiveI6xSnapshot();
//     remote_online = rc_data.is_online;
//     // 富斯驱动已在快照中维护在线状态，IMU 单独原子复制。
//     const uint32_t irq = __get_PRIMASK();
//     __disable_irq();
//     const auto sample = attitude;
//     __set_PRIMASK(irq);
//     if (sample.valid && std::isfinite(sample.yaw_rad)) imu_data = sample;
//     auto& yaw = Dyaw::Instance();
//     // IMU 样本超过 100ms 后传 NaN，让 Dyaw 的有效性检查阻止使用过期世界角。
//     yaw.SetImuYaw(imu_data.valid && now-imu_data.sample_tick <= 100U
//         ? imu_data.yaw_rad : std::numeric_limits<float>::quiet_NaN());
//     yaw.Update();
//     robot_angle::Instance().Update(sample);
//     if (robot_angle::Instance().IsChassisOnline())
//         chassis_fetch_data = robot_angle::Instance().GetChassisFeedback();
//     gimbal_fetch_data.Dyaw_motor_single_round_angle = yaw.GetRelativeAngle()*RAD_2_DEGREE;
//     gimbal_fetch_data.gimbal_imu_data.Dyaw = yaw.GetData().world_yaw*RAD_2_DEGREE;
//     gimbal_fetch_data.gimbal_imu_data.DyawTotalAngle = imu_data.yaw_total;
// }
    static void FetchFeedback() {
    const auto& input = I6xControl::GetState();
    rc_data = input.rc;
    remote_online = rc_data.is_online;

    if (input.imu.valid && std::isfinite(input.imu.yaw_rad)) {
        imu_data = input.imu;
    }

    const auto& yaw = Dyaw::Instance();
    gimbal_fetch_data.Dyaw_motor_single_round_angle =
        yaw.GetRelativeAngle() * RAD_2_DEGREE;

    const auto& chassis = robot_angle::Instance();
    if (chassis.IsChassisOnline()) {
        chassis_fetch_data = chassis.GetChassisFeedback();
    }
}

/** 获取云台相对底盘的实际偏角，供底盘速度坐标变换与跟随误差计算。 */
static void CalcOffsetAngle() {
    // 参考工程从云台反馈取角；本工程 Dyaw 已完成编码器零位和方向处理。
    chassis_ctrl_buff.offset_angle_original = NormalizeDeg(gimbal_fetch_data.Dyaw_motor_single_round_angle);
}



/* ---------------------------------------------------------------------------
 * 【模块 6】上位机三通道超时（云台 / 底盘 / 赛事）
 * 说明：三条通道各自维护是否收到与是否离线，一条通道的数据不给其他通道续期；
 *       离线时清空对应缓冲并停火、关摩擦轮/升降，避免旧目标继续被执行。
 * ------------------------------------------------------------------------- */
/** 云台通道超时：清除云台缓冲并停火、关闭摩擦轮/升降，使旧目标不能继续执行。 */
static void UC_Gimbal_OfflineHandler() {
    ucs_timeout.gimbal_offline = true;
    gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
    gimbal_ctrl_buff.sentry_mode = ZERO_MODE; // 同步清缓冲，避免后面的 Handler 再次使能
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    gimbal_cmd_send.Dyaw_wz = 0;
    func_cmd_send.shoot_mode = SHOOT_OFF;
    func_cmd_send.friction_mode = FRICTION_OFF;
    func_cmd_send.isEnable_elevator = 0;
    host_world_target_valid = false;
}
/** 收到有效云台帧后恢复通道在线标志，具体目标已由 UCS_CmdHandle 更新。 */
static void UC_Gimbal_OnlineHandler() { ucs_timeout.gimbal_offline = false; }
/** 底盘通道超时：底盘零力、速度清零并停止升降，不借用云台帧刷新底盘寿命。 */
static void UC_Chassis_OfflineHandler() {
    ucs_timeout.chassis_offline = true;
    chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
    chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0;
    func_cmd_send.isEnable_elevator = 0;
}
/** 收到有效底盘帧后清除底盘通道离线标志。 */
static void UC_Chassis_OnlineHandler() { ucs_timeout.chassis_offline = false; }
/** 赛事命令超时：撤销待交给裁判模块的请求，保留总量记录防止重复申请。 */
static void UC_Match_OfflineHandler() {
    ucs_timeout.match_offline = true;
    sentry_request_pending = sentry_request_ready = false;
}
/** 收到新的赛事交互帧后恢复赛事命令通道在线状态。 */
static void UC_Match_OnlineHandler() { ucs_timeout.match_offline = false; }



/* ---------------------------------------------------------------------------
 * 【模块 7】命令发布与执行入口
 * 说明：把最终命令交给实际执行模块——Dyaw 世界角目标、板间底盘命令、三轴折叠机构；
 *       本函数不执行电机 PID，也不重复初始化执行器。yaw 丢失参考时联动停车，
 *       但升降/折叠测试要求 yaw 零力，不能因此误关升降。
 * ------------------------------------------------------------------------- */
/** 参考工程先发布消息，本工程直接调用现有类接口；此函数仍不执行电机 PID。 */
static void PublishCommands() {
    auto& yaw = Dyaw::Instance();
    const bool enable = remote_online && robot_state == ROBOT_READY &&
        gimbal_cmd_send.is_enable4310 && gimbal_cmd_send.gimbal_mode != GIMBAL_ZERO_FORCE;
    yaw.SetEnable(enable);
    yaw.Update();  // 首次使能时先建立有效世界角目标，再下发命令。
    if (enable && yaw.IsReady()) {
        if (gimbal_cmd_send.gimbal_mode == GIMBAL_GYRO_MODE) {
            host_world_target = gimbal_cmd_send.Dyaw*DEGREE_2_RAD;
            host_world_target_valid = true;
        } else {
            // 速控模式每周期对世界角积分；首次进入或失联恢复时从实际朝向开始。
            if (!host_world_target_valid) host_world_target = yaw.GetData().world_yaw;
            host_world_target_valid = true;
            host_world_target = std::remainder(host_world_target +
                gimbal_cmd_send.Dyaw_wz*DEGREE_2_RAD*cmd_dt, 2.0f*PI);
        }
        yaw.SetWorldTargetAngle(host_world_target);
    } else {
        host_world_target_valid = false;
        yaw.SetEnable(false);
    }
    if (enable && !yaw.IsReady()) {
        // 只有本应工作的 yaw 丢失参考时联动停车；升降测试本来就要求 yaw 零力，不能误关升降。
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        func_cmd_send.shoot_mode = SHOOT_OFF;
        func_cmd_send.friction_mode = FRICTION_OFF;
        func_cmd_send.isEnable_elevator = 0;
    }
    yaw.RunControl();
    robot_angle::Instance().SendChassisCommand(chassis_cmd_send);
    // 原升降命令发布位置适配为现有三轴折叠执行入口；本任务内只执行一次。
    const bool fold_run = ctrl_mode == RC_Ctrl && remote_online && robot_state == ROBOT_READY;
    FoldCommandTaskStep(rc_data, fold_run, func_cmd_send.fold_requested,
                        func_cmd_send.Xpitch_step_rad, func_cmd_send.Xyaw_step_rad);
    const float actual_xyaw = Xyaw::Instance().GetRelativeAngle();
    const float actual_xpitch = Xpicth::Instance().GetRelativeAngle();
    if (std::isfinite(actual_xyaw)) gimbal_fetch_data.Xyaw = actual_xyaw * RAD_2_DEGREE;
    if (std::isfinite(actual_xpitch)) gimbal_fetch_data.Xpitch = actual_xpitch * RAD_2_DEGREE;
    // 发射执行模块仍通过最终命令接口接入。
}
} // namespace



/* ---------------------------------------------------------------------------
 * 【模块 8】四个上位机反馈帧缓存对象（0x60~0x63）
 * 说明：本层只负责填字段，封包、SUMCRC 与异步缓存由 USB_GPS 模块完成；
 *       0x62/0x63 由外部裁判/雷达模块经 RobotCMDSet*Feedback 填入。
 * ------------------------------------------------------------------------- */
USB_GPS_Send_60_RealTime_s ucs_season_60_fed{}; // 0x60：姿态、实际速度、加速度反馈
USB_GPS_Send_61_NonRealTime_s ucs_normal_61_fed{}; // 0x61：模式、实际姿态、受击和弹速反馈
USB_GPS_Send_62_MatchStatus_s ucs_game_62_fed{}; // 0x62：由外部裁判模块填入赛事状态
USB_GPS_Send_63_Radar_s ucs_location_63_fed{}; // 0x63：由外部雷达模块填入约定的原始载荷
USB_GPS_Send_64_Remote_s ucs_remote_64_fed{};


/* ---------------------------------------------------------------------------
 * 【模块 9】初始化
 * 说明：只复位本层业务状态；电机、DR16、USB 的硬件初始化仍由各自模块负责，
 *       因此这里不重复 RemoteControlInit/VisionInit，也不会重复初始化。
 * ------------------------------------------------------------------------- */
/** 初始化本层业务状态；电机、DR16 和 USB 的硬件初始化仍由各自模块负责。 */
void RobotCMDInit(void) {
    if (initialized) return;
    // RobotInit 已初始化 DR16/USB；这里不重复 RemoteControlInit/VisionInit。
    last_cmd_tick = sentry_last_timer = HAL_GetTick();
    gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
    func_cmd_send.shoot_mode = SHOOT_OFF;
    func_cmd_send.friction_mode = FRICTION_OFF;
    func_cmd_send.isEnable_elevator = 0; // 本工程使用折叠机构，不启动旧升降校准
    func_cmd_send.fold_requested = false;
    Dyaw::Instance().InitRobotControl();
    chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
    chassis_cmd_send.loader_mode = LOAD_STOP;
    robot_state = ROBOT_READY;
    initialized = true;
}



/* ---------------------------------------------------------------------------
 * 【模块 10】上位机命令解析（0x10 云台 / 0x11 底盘 / 0x12 赛事）
 * 说明：保持参考工程三段顺序，每段都是 校验 -> 写中间缓冲 -> 判超时；协议枚举与
 *       本工程枚举顺序不同，必须显式转换，不能直接赋值。
 * ------------------------------------------------------------------------- */
/** 上位机命令处理：保留参考工程的自瞄/扫描、底盘、赛事三段处理顺序。 */
void UCS_CmdHandle(void) {
    const uint32_t now = HAL_GetTick();
    // 第一段：0x10，gimbal_id=1 表示自瞄更新，=2 表示扫描更新，=0 不重复消费。
    const auto& gimbal = vision_recv_data->gimbal_cmd;
    if (vision_recv_data->gimbal_id != 0U) {
        const bool aim = gimbal.gimbal_mode == USB_GPS_GIMBAL_AIM;
        const float big_yaw = gimbal.Dyaw_mode == USB_GPS_BIG_YAW_ANGLE
            ? gimbal.Dyaw.Dyaw_angle : gimbal.Dyaw.Dyaw_wz;
        // 同一个字段在角度/速度模式下含义不同；非有限值、非法弹频和扫描参数不执行。
        const bool valid = std::isfinite(big_yaw) && gimbal.bull_freq <= 30U &&
            (aim ? (std::isfinite(gimbal.gimbal_aim.Xyaw_aim) && std::isfinite(gimbal.gimbal_aim.Xpitch_aim))
                 : (std::isfinite(gimbal.gimbal_scan.Xyaw_scan) && std::isfinite(gimbal.gimbal_scan.Xyaw_range) &&
                    gimbal.gimbal_scan.Xyaw_range >= 0 && gimbal.gimbal_scan.Xpitch_ward <= 1U));
        ucs_timeout.gimbal_seen = valid;
        if (valid) {
            func_cmd_send.shoot_mode = gimbal.shoot_mode ? SHOOT_ON : SHOOT_OFF;
            func_cmd_send.fire_mode = 0;
            func_cmd_send.friction_mode = FRICTION_ON;
            func_cmd_send.shoot_rate = gimbal.bull_freq;
            func_cmd_send.bullet_speed = 20;
            // USB 的 0/1 表示速度/角度；本层的 1/2 表示角度/速度，必须显式转换。
            gimbal_ctrl_buff.Dyaw_mode = gimbal.Dyaw_mode == USB_GPS_BIG_YAW_ANGLE
                ? static_cast<uint8_t>(GIMBAL_GYRO_MODE) : GIMBAL_ROTATE_MODE;
            gimbal_ctrl_buff.Dyaw_angle = gimbal.Dyaw_mode == USB_GPS_BIG_YAW_ANGLE
                ? std::remainder(big_yaw, 2.0f*PI)*RAD_2_DEGREE : gimbal_fetch_data.gimbal_imu_data.Dyaw;
            gimbal_ctrl_buff.Dyaw_wz = gimbal.Dyaw_mode == USB_GPS_BIG_YAW_SPEED
                ? big_yaw*RAD_2_DEGREE : 0;
            if (aim) {
                // 自瞄：直接给小 yaw/pitch 目标；小 yaw 沿用参考机构的方向取反。
                gimbal_ctrl_buff.sentry_mode = TRACK_MODE;
                gimbal_ctrl_buff.Xyaw = -gimbal.gimbal_aim.Xyaw_aim*RAD_2_DEGREE;
                gimbal_ctrl_buff.Xpitch = gimbal.gimbal_aim.Xpitch_aim*RAD_2_DEGREE;
                gimbal_ctrl_buff.Xyaw_range = 0;
                gimbal_ctrl_buff.Xyaw_scan = gimbal_fetch_data.Xyaw;
            } else {
                // 扫描：只存中心、总范围及高度挡位，具体轨迹由 GimbalBuff_Handler 生成。
                gimbal_ctrl_buff.sentry_mode = SNAK_MODE;
                gimbal_ctrl_buff.Xyaw_scan = -gimbal.gimbal_scan.Xyaw_scan*RAD_2_DEGREE;
                gimbal_ctrl_buff.Xyaw_range = gimbal.gimbal_scan.Xyaw_range*RAD_2_DEGREE;
                gimbal_ctrl_buff.Xpitch_ward = gimbal.gimbal_scan.Xpitch_ward;
                gimbal_ctrl_buff.Xyaw = gimbal_fetch_data.Xyaw;
                gimbal_ctrl_buff.Xpitch = gimbal_fetch_data.Xpitch;
            }
            UC_Gimbal_OnlineHandler();
        }
        vision_recv_data->gimbal_id = 0; // USB 快照已消费，释放本地 ID
    }
    if (!ucs_timeout.gimbal_seen || now-vision_recv_data->last_gimbal_rx_ms > UC_TIMEOUT_MS)
        UC_Gimbal_OfflineHandler();

    // 第二段：0x11，速度 m/s、跟随角 rad；使用独立接收时间判断超时。
    if (vision_recv_data->chassis_id == 1U) {
        const auto& chassis = vision_recv_data->chassis_cmd;
        ucs_timeout.chassis_seen = chassis.chassis_mode <= USB_GPS_CHASSIS_SEPARATE &&
            chassis.robot_pose <= USB_GPS_POSE_DEFEND && std::isfinite(chassis.vx) &&
            std::isfinite(chassis.vy) && std::isfinite(chassis.follow_gimbal_angle);
        if (ucs_timeout.chassis_seen) {
            // 协议枚举与本工程枚举顺序不同，不能像参考工程那样直接赋值。
            switch (chassis.chassis_mode) {
            case USB_GPS_CHASSIS_FOLLOW: chassis_ctrl_buff.chassis_mode_send = CHASSIS_FOLLOW_GIMBAL_YAW; break;
            case USB_GPS_CHASSIS_SPIN: chassis_ctrl_buff.chassis_mode_send = CHASSIS_ROTATE; break;
            default: chassis_ctrl_buff.chassis_mode_send = CHASSIS_NO_FOLLOW; break;
            }
            // 本工程底盘速度也是 ROS 的 x 前/y 左，不照搬参考车的 vy 反向。
            sentry_requested_pose = chassis.robot_pose == USB_GPS_POSE_MOVE ? 3U : chassis.robot_pose;
            chassis_ctrl_buff.vx = chassis.vx;
            chassis_ctrl_buff.vy = chassis.vy;
            chassis_ctrl_buff.advance_angle = chassis.chassis_mode == USB_GPS_CHASSIS_FOLLOW
                ? NormalizeDeg(chassis.follow_gimbal_angle*RAD_2_DEGREE) : 0;
            chassis_ctrl_buff.wz = chassis.chassis_mode == USB_GPS_CHASSIS_SPIN ? 1.2f : 0;
            // 参考工程的功率/超电自适应转速依赖未接入的反馈，保留其基础转速 1.2 圈/s。
            func_cmd_send.isEnable_elevator = 0;
            // V4.0.0 的 0x11 不含升降目标，上位机命令不使能升降。
            UC_Chassis_OnlineHandler();
        }
        vision_recv_data->chassis_id = 0;
    }
    if (!ucs_timeout.chassis_seen || now-vision_recv_data->last_chassis_rx_ms > UC_TIMEOUT_MS)
        UC_Chassis_OfflineHandler();

    // 第三段：0x12，购买目标只向上更新；这里只提出请求，不在 USB 任务中直接执行购买。
    if (vision_recv_data->game_ite_id == 1U) {
        const auto& request = vision_recv_data->game_its_cmd;
        if (request.is_buy_pill && request.buy_pill > sentry_adec_cmd.buy_pill) {
            sentry_adec_cmd = request; // 沿用参考工程：只增加待购买总量
            sentry_request_pending = true;
        }
        ucs_timeout.match_seen = true;
        UC_Match_OnlineHandler();
        vision_recv_data->game_ite_id = 0;
    }
    if (!ucs_timeout.match_seen || now-vision_recv_data->last_match_rx_ms > UC_TIMEOUT_MS)
        UC_Match_OfflineHandler();
}



/* ---------------------------------------------------------------------------
 * 【模块 11】云台缓冲处理：大 yaw（角度/速控）+ 小云台（自瞄/扫描/零力）
 * 说明：把中间缓冲翻译成云台顶层指令，是扫描轨迹与限位的唯一生成点；扫描方向、
 *       范围用函数内 static 保存，退出扫描或切到安全模式时必须复位。
 * ------------------------------------------------------------------------- */
void GimbalBuff_Handler(void) {  // 云台中间缓冲 -> 云台顶层指令
    // 补齐参考工程的零力透传，避免比赛未开始时沿用上一周期的使能模式。
    gimbal_cmd_send.gimbal_mode = gimbal_ctrl_buff.Dyaw_mode;
    static volatile uint8_t Init_flag = 0; //0为未初始化，1为已初始化
    static volatile uint8_t Init_pitch = 0;  // pitch 扫描方向初始化标志
    //大yaw控制帧处理
    if (gimbal_ctrl_buff.Dyaw_mode == GIMBAL_GYRO_MODE) {  // 大 yaw 走角度闭环
        gimbal_cmd_send.gimbal_mode = gimbal_ctrl_buff.Dyaw_mode;  // 把模式透传给云台应用

        const float target_single_deg = gimbal_ctrl_buff.Dyaw_angle;
        const float current_single_deg = gimbal_fetch_data.gimbal_imu_data.Dyaw;
        const float current_total_deg = gimbal_fetch_data.gimbal_imu_data.DyawTotalAngle;

        if (std::isfinite(target_single_deg) &&
            std::isfinite(current_single_deg) &&
            std::isfinite(current_total_deg))
        {
            const float delta_deg =
                std::remainder(target_single_deg - current_single_deg, 360.0f);

            gimbal_cmd_send.Dyaw = current_total_deg + delta_deg;
        }
    }
    else if (gimbal_ctrl_buff.Dyaw_mode == GIMBAL_ROTATE_MODE) {  // 大 yaw 走速度闭环
        gimbal_cmd_send.gimbal_mode = GIMBAL_ROTATE_MODE;  // 模式透传
        gimbal_cmd_send.Dyaw_wz = gimbal_ctrl_buff.Dyaw_wz;  // 角速度目标透传（度/秒）
    }

    //小yaw和pitch控制模式
    if (gimbal_ctrl_buff.sentry_mode == TRACK_MODE) { //自瞄模式
        gimbal_cmd_send.Xyaw = gimbal_ctrl_buff.Xyaw;  // 小 yaw 目标透传
        gimbal_cmd_send.Xpitch = gimbal_ctrl_buff.Xpitch;  // pitch 目标透传
        Init_flag = 0;  // 退出扫描时复位小 yaw 扫描状态
        Init_pitch = 0;  // 退出扫描时复位 pitch 扫描状态
    }
    else if (gimbal_ctrl_buff.sentry_mode == SNAK_MODE) { //扫描模式

        static volatile uint8_t flag_yaw_direction = 0; //0为向负方向，1为正方向
        float small_yaw_max = gimbal_ctrl_buff.Xyaw_scan + gimbal_ctrl_buff.Xyaw_range / 2.0f; //最大范围
        float small_yaw_min = gimbal_ctrl_buff.Xyaw_scan - gimbal_ctrl_buff.Xyaw_range / 2.0f; //最小范围

        //限制最大最小值
        if (small_yaw_max >= 60.0f) small_yaw_max = 60.0f;  // 上界不超过机械限位 60°
        if (small_yaw_min <= -60.0f) small_yaw_min = -60.0f;  // 下界不低于 -60°

        small_yaw_max = std::clamp(small_yaw_max, -60.0f, 60.0f);
        small_yaw_min = std::clamp(small_yaw_min, -60.0f, 60.0f);
        //方向初始化
        if (!Init_flag) { //初始化
            if (gimbal_fetch_data.Xyaw >= small_yaw_min) { // 优先向负方向
                flag_yaw_direction = 0; //初始化问向负方向
            }
            else { //如果不能向负方向，则优先向正方向
                flag_yaw_direction = 1;  // 设定向正方向
            }
            Init_flag = 1; //初始化完成
        }
        if (gimbal_ctrl_buff.Xyaw_range == 0) {  // 摆幅为 0 表示不扫描，仅定点
            gimbal_cmd_send.Xyaw = gimbal_ctrl_buff.Xyaw_scan;  // 目标角固定为扫描中心角
        }
        //扫描模式控制
        else if (flag_yaw_direction == 0) { //正方向移动
            gimbal_cmd_send.Xyaw -= 90.0f * cmd_dt; //90°/s（按本工程实际任务周期换算）
            if (gimbal_fetch_data.Xyaw <= small_yaw_min) {  // 到达下界
                flag_yaw_direction = 1; //如果达到最小值则向正方向扫描
            }
        }
        else if (flag_yaw_direction == 1) { //负方向移动
            gimbal_cmd_send.Xyaw += 90.0f * cmd_dt; //90°/s
            if (gimbal_fetch_data.Xyaw >= small_yaw_max) {  // 到达上界
                flag_yaw_direction = 0; //如果达到最大值则向负方向扫描
            }
        }

        // 保留参考工程的两档 pitch 扫描范围，V4.0.0 使用低/高两档。
        static volatile uint8_t flag_pitch_direction = 0;  // pitch 当前扫描方向
        static float pitch_max = 0;  // pitch 扫描上界
        static float pitch_min = 0;  // pitch 扫描下界
        switch (gimbal_ctrl_buff.Xpitch_ward) {  // 依据挡位选择扫描范围
        case 0: //低挡位
            pitch_max = 0.0f;
            pitch_min = 0.0f;
            break;
        case 1: //高挡位
            pitch_max = 0.0f;
            pitch_min = 0.0f;
            break;
        default:  // 非法档位在 UCS_CmdHandle 中已被拒绝
            break;
        }

        if (!Init_pitch) { //初始化
            if (gimbal_fetch_data.Xpitch >= pitch_min) { // 优先向负方向
                flag_pitch_direction = 0; //初始化问向负方向
            }
            else { //如果不能向负方向，则优先向正方向
                flag_pitch_direction = 1;  // 设定向上扫
            }
            Init_pitch = 1; //初始化完成
        }

        if (flag_pitch_direction == 0) { //正方向移动
            gimbal_cmd_send.Xpitch -= 110.0f * cmd_dt; //110°/s（按本工程实际任务周期换算）
            if (gimbal_fetch_data.Xpitch <= pitch_min) {  // 到达下界
                flag_pitch_direction = 1; //如果达到最小值则向正方向扫描
            }
        }
        else if (flag_pitch_direction == 1) { //负方向移动
            gimbal_cmd_send.Xpitch += 110.0f * cmd_dt; //110°/s
            if (gimbal_fetch_data.Xpitch >= pitch_max) {  // 到达上界
                flag_pitch_direction = 0; //如果达到最大值则向负方向扫描
            }
        }
    }
    else { //云台安全模式
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;  // 云台整体切零力
        Init_flag = 0;  // 复位小 yaw 扫描状态
        Init_pitch = 0; // 安全模式也复位 pitch 扫描方向
    }
}



/* ---------------------------------------------------------------------------
 * 【模块 12】控制权切换与命令生成（遥控分支 / 上位机分支）
 * 说明：四拨杆全 HIGH 为上位机，其余组合为遥控；切换时先清零上一控制源留下的命令，
 *       防止模式残留。遥控分支按拨杆组合进入安全、折叠/小云台测试、小陀螺、普通遥控；
 *       上位机分支只负责清场与门控，真正的命令解析在 UCS_CmdHandle（模块 10）。
 * ------------------------------------------------------------------------- */
void robot_ctrl(void) {  // 控制权切换与主控分发
    using namespace FSi6XConfig;
    const auto& sw = rc_data.switch_position;
    const Ctrl_Mode_e previous_mode = ctrl_mode;
    static bool remote_target_valid = false;

    // 保留原控制权切换位置，四拨杆全 HIGH 为上位机，其余组合为遥控。
    if (switch_is_high(sw[SWA]) && switch_is_high(sw[SWB]) &&
        switch_is_high(sw[SWC]) && switch_is_high(sw[SWD])) {
        ctrl_mode = UC_Ctrl;
    }
    else {
        ctrl_mode = RC_Ctrl;
    }
    func_cmd_send.Xyaw_step_rad = 0.0f;
    func_cmd_send.Xpitch_step_rad = 0.0f;

    if (ctrl_mode == RC_Ctrl) {  // 遥控器控制分支
        // 沿用原遥控分支的停火默认值；旋钮发射入口尚未接入本模块。
        func_cmd_send.friction_mode = FRICTION_OFF;
        func_cmd_send.shoot_mode = SHOOT_OFF;
        func_cmd_send.fire_mode = 0;
        func_cmd_send.shoot_rate = 0.0f;
        func_cmd_send.isEnable_elevator = 0;

        if (!remote_online || !ValidRemoteSwitches(rc_data) ||
            (switch_is_high(sw[SWA]) && switch_is_low(sw[SWB]) &&
             switch_is_low(sw[SWC]) && switch_is_high(sw[SWD]))) {
            // A高/B低/C低/D高：安全模式。
            gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
            chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
            chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0.0f;
            func_cmd_send.fold_requested = false;
            remote_target_valid = false;
        }
        else {
            if (!remote_target_valid || previous_mode != RC_Ctrl) {
                if (std::isfinite(gimbal_fetch_data.gimbal_imu_data.Dyaw)) {
                    gimbal_ctrl_buff.Dyaw_angle = gimbal_fetch_data.gimbal_imu_data.Dyaw;
                    remote_target_valid = true;
                }
            }
            if (switch_is_low(sw[SWB])) {
                func_cmd_send.fold_requested = false;  // B回 LOW：机构顺序回零
            }

            if (switch_is_low(sw[SWA]) && switch_is_high(sw[SWB]) &&
                switch_is_low(sw[SWD]) &&
                (switch_is_low(sw[SWC]) || switch_is_mid(sw[SWC]))) {  // 原升降测试 -> 折叠/小云台测试
                remote_target_valid = false; // 机构测试退出后从实际朝向重建大 yaw 目标
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
                gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
                chassis_ctrl_buff.chassis_mode_send = CHASSIS_NO_FOLLOW;
                chassis_ctrl_buff.vx = 0.0f;
                chassis_ctrl_buff.vy = 0.0f;
                chassis_ctrl_buff.wz = 0.0f;

                if (switch_is_low(sw[SWC])) {  // A低/B高/C低/D低：先折叠，完成后控制 Xpitch
                    func_cmd_send.fold_requested = true;
                    func_cmd_send.Xpitch_step_rad = I6xControl::kPitchSign *
                        msp(Rocker(rc_data.channel[RIGHT_Y]), -1.0f, 1.0f,
                            -I6xControl::kPitchSpeed, I6xControl::kPitchSpeed) * cmd_dt;
                }
                else if (switch_is_mid(sw[SWC])) {  // A低/B高/C中/D低：折叠完成后控制 Xyaw
                    if (func_cmd_send.fold_requested) {
                        func_cmd_send.Xyaw_step_rad = I6xControl::kXyawSign *
                            msp(Rocker(rc_data.channel[RIGHT_Y]), -1.0f, 1.0f,
                                -I6xControl::kXyawSpeed, I6xControl::kXyawSpeed) * cmd_dt;
                    }
                }
            }
            else if (switch_is_high(sw[SWA]) && switch_is_low(sw[SWB]) &&
                     switch_is_low(sw[SWC]) && switch_is_low(sw[SWD])) {  // 原底盘测试 -> 小陀螺
                chassis_ctrl_buff.chassis_mode_send = CHASSIS_ROTATE;
                chassis_ctrl_buff.advance_angle = 0.0f;
                chassis_ctrl_buff.wz = I6xControl::kSpinSpeed / (2.0f * PI);  // 圈/s
                chassis_ctrl_buff.vx = I6xControl::kForwardSign *
                    msp(Rocker(rc_data.channel[LEFT_Y]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                chassis_ctrl_buff.vy = I6xControl::kLeftSign *
                    msp(Rocker(rc_data.channel[LEFT_X]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_GYRO_MODE;
                gimbal_ctrl_buff.sentry_mode = TRACK_MODE;
            }
            else {  // 原跑图分支：富斯普通遥控
                chassis_ctrl_buff.chassis_mode_send = CHASSIS_NO_FOLLOW;
                chassis_ctrl_buff.advance_angle = 0.0f;
                chassis_ctrl_buff.wz = 0.0f;
                chassis_ctrl_buff.vx = I6xControl::kForwardSign *
                    msp(Rocker(rc_data.channel[LEFT_Y]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                chassis_ctrl_buff.vy = I6xControl::kLeftSign *
                    msp(Rocker(rc_data.channel[LEFT_X]), -1.0f, 1.0f,
                        -I6xControl::kMoveSpeed, I6xControl::kMoveSpeed) * 0.001f;
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_GYRO_MODE;
                gimbal_ctrl_buff.sentry_mode = TRACK_MODE;
            }

            // 保留原来的角度累加、回绕处理。使用当前工程实际的大 yaw 方向与速度。
            if (gimbal_ctrl_buff.Dyaw_mode == GIMBAL_GYRO_MODE && remote_target_valid) {
                gimbal_ctrl_buff.Dyaw_angle +=
                    msp(Rocker(rc_data.channel[RIGHT_X]), -1.0f, 1.0f,
                        -I6xControl::kDyawSpeed, I6xControl::kDyawSpeed) * cmd_dt * RAD_2_DEGREE;
                if (gimbal_ctrl_buff.Dyaw_angle >= 180.0f) {
                    gimbal_ctrl_buff.Dyaw_angle -= 360.0f;
                }
                else if (gimbal_ctrl_buff.Dyaw_angle <= -180.0f) {
                    gimbal_ctrl_buff.Dyaw_angle += 360.0f;
                }
            }
            else if (!remote_target_valid) {
                gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            }
        }
    }
    else if (ctrl_mode == UC_Ctrl) {  // 原上位机控制分支
        remote_target_valid = false;
        func_cmd_send.fold_requested = false;
        if (previous_mode != UC_Ctrl) {
            gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
            chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
            chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0.0f;
            func_cmd_send.shoot_mode = SHOOT_OFF;
            func_cmd_send.friction_mode = FRICTION_OFF;
            func_cmd_send.shoot_rate = 0.0f;
        }
        UCS_CmdHandle();
        if (!remote_online || !ValidRemoteSwitches(rc_data) || !referee_received ||
            HAL_GetTick()-last_referee_tick > 500U || !ucs_game_62_fed.game_progress) {
            func_cmd_send.shoot_mode = SHOOT_OFF;
            func_cmd_send.friction_mode = FRICTION_OFF;
            func_cmd_send.isEnable_elevator = 0;
            gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
            gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
            chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
            chassis_ctrl_buff.vx = chassis_ctrl_buff.vy = chassis_ctrl_buff.wz = 0.0f;
            gimbal_ctrl_buff.Dyaw_angle = gimbal_fetch_data.gimbal_imu_data.Dyaw;
        }
    }
}


/* ---------------------------------------------------------------------------
 * 【模块 13】底盘缓冲转换：中间命令 -> 本工程 CAN 帧
 * 说明：单位从 m/s、圈/s 换算为 mm/s、0.01rad/s、0.01deg；跟随角拆成实测偏角与
 *       叠加跟随目标后的合成误差两份，避免两者混用，也不覆盖真实偏角。
 * ------------------------------------------------------------------------- */
/** 底盘缓冲转换：保留参考工程的原始偏角/最终跟随偏角两份数据。 */
void ChassisBuff_Handler(void) {
    chassis_cmd_send = {};
    chassis_cmd_send.loader_mode = LOAD_STOP;
    chassis_cmd_send.chassis_mode = chassis_ctrl_buff.chassis_mode_send;
    chassis_cmd_send.gimbal_mode = gimbal_cmd_send.gimbal_mode == GIMBAL_ZERO_FORCE
        ? GIMBAL_ZERO_FORCE : GIMBAL_GYRO_MODE;
    // 本工程 CAN 是 mm/s、0.01rad/s、0.01deg；参考工程是 0.01m/s、0.1圈/s。
    chassis_cmd_send.vx = static_cast<int16_t>(std::clamp(chassis_ctrl_buff.vx*1000.0f, -32767.0f, 32767.0f));
    chassis_cmd_send.vy = static_cast<int16_t>(std::clamp(chassis_ctrl_buff.vy*1000.0f, -32767.0f, 32767.0f));
    chassis_cmd_send.offset_angle = static_cast<int16_t>(chassis_ctrl_buff.offset_angle_original*100.0f);
    chassis_ctrl_buff.offset_final = NormalizeDeg(chassis_ctrl_buff.offset_angle_original +
        (chassis_ctrl_buff.chassis_mode_send == CHASSIS_FOLLOW_GIMBAL_YAW ? chassis_ctrl_buff.advance_angle : 0));
    // 修正参考工程负向越界仍减 360 的笔误，NormalizeDeg 同时处理两种过零。
    if (chassis_ctrl_buff.chassis_mode_send == CHASSIS_FOLLOW_GIMBAL_YAW &&
        abs(chassis_ctrl_buff.advance_angle) > 0.01f) {
        // 当前 CAN 结构没有 final_offset，不能覆盖真实偏角，否则底盘平移坐标系会错。
        // 仅此不匹配处改成显式角速度，跟随误差仍使用参考工程的 offset_final。
        const float omega = std::clamp(chassis_ctrl_buff.offset_final*DEGREE_2_RAD*3.0f, -4.0f, 4.0f);
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        chassis_cmd_send.wz = static_cast<int16_t>(omega*100.0f);
    } else if (chassis_ctrl_buff.chassis_mode_send == CHASSIS_ROTATE) {
        // 本工程底层的 ROTATE 分支固定转速，改走独立模式才能保持参考上层指定的转速。
        chassis_cmd_send.chassis_mode = CHASSIS_NO_FOLLOW;
        chassis_cmd_send.wz = static_cast<int16_t>(std::clamp(chassis_ctrl_buff.wz*2.0f*PI*100.0f, -32767.0f, 32767.0f));
    } else if (chassis_ctrl_buff.chassis_mode_send == CHASSIS_NO_FOLLOW) {
        chassis_cmd_send.wz = static_cast<int16_t>(std::clamp(chassis_ctrl_buff.wz*2.0f*PI*100.0f, -32767.0f, 32767.0f));
    }
}

/* ---------------------------------------------------------------------------
 * 【模块 14】安全保护与裁判/赛事逻辑
 * 说明：EmergencyHandler 是发布前最后一道闸——遥控失联、非法拨杆或急停组合时清零
 *       全部输出并统一限位；其后是裁判/赛事交互、受击保持与实际姿态回传。
 * ------------------------------------------------------------------------- */
/** 发布前的统一保护：遥控失联、非法拨杆或 A高/B低/C低/D高时清零输出。 */
static void EmergencyHandler() {
    const auto& sw = rc_data.switch_position;
    const bool emergency_stop =
        switch_is_high(sw[FSi6XConfig::SWA]) &&
        switch_is_low(sw[FSi6XConfig::SWB]) &&
        switch_is_low(sw[FSi6XConfig::SWC]) &&
        switch_is_high(sw[FSi6XConfig::SWD]);
    const bool stop = !remote_online ||
        !ValidRemoteSwitches(rc_data) || emergency_stop;
    if (stop) {
        robot_state = ROBOT_STOP;
        gimbal_cmd_send.gimbal_mode = GIMBAL_ZERO_FORCE;
        gimbal_cmd_send.is_enable4310 = 0;
        gimbal_ctrl_buff.Dyaw_mode = GIMBAL_ZERO_FORCE;
        gimbal_ctrl_buff.sentry_mode = ZERO_MODE;
        chassis_cmd_send.chassis_mode = CHASSIS_ZERO_FORCE;
        chassis_cmd_send.vx = chassis_cmd_send.vy = chassis_cmd_send.wz = 0;
        chassis_ctrl_buff.chassis_mode_send = CHASSIS_ZERO_FORCE;
        func_cmd_send.shoot_mode = SHOOT_OFF;
        func_cmd_send.friction_mode = FRICTION_OFF;
        func_cmd_send.isEnable_elevator = 0;
        func_cmd_send.fold_requested = false;
        func_cmd_send.Xyaw_step_rad = 0.0f;
        func_cmd_send.Xpitch_step_rad = 0.0f;
    } else if (robot_state == ROBOT_STOP) {
        // 参考工程恢复时校正小 yaw；本工程无该函数，使用实际反馈重置目标防止跳变。
        gimbal_ctrl_buff.Xyaw = gimbal_fetch_data.Xyaw;
        gimbal_ctrl_buff.Xpitch = gimbal_fetch_data.Xpitch;
        robot_state = ROBOT_READY;
    }
    LIMIT_MIN_MAX(gimbal_cmd_send.Xpitch, -20.0f, 13.4f);
    LIMIT_MIN_MAX(gimbal_cmd_send.Xyaw, -60.0f, 60.0f);
    func_cmd_send.elevator_height_target = std::min<uint8_t>(func_cmd_send.elevator_height_target, 110U);
}

/** 本工程没有 rm_referee/ref26_data_t，只适配已有的底盘裁判反馈和外部输入。 */
void ref_energy_handler(void) {
    if (robot_angle::Instance().IsChassisOnline() && chassis_fetch_data.reference_online_state) {
        ucs_normal_61_fed.bullet_speed = chassis_fetch_data.bullet_speed/1024.0f;
    }
    // 沿用参考工程断电/热量保护的作用；原始裁判帧解析仍由外部裁判模块负责。
    if (referee_received) {
        if (HAL_GetTick()-last_referee_tick > 500U || ucs_game_62_fed.shooter_locked ||
            ucs_game_62_fed.shoot_heat_percent == 255U) {
            func_cmd_send.shoot_mode = SHOOT_OFF;
            func_cmd_send.friction_mode = FRICTION_OFF;
            func_cmd_send.shoot_rate = 0;
        }
    }
}

/** 将外部确认的实际哨兵姿态同步给上位机，不能直接回显请求姿态冒充执行结果。 */
void Sentry_adec_Handler(void) {
    ucs_normal_61_fed.sentinel_pose = robot_pose; // 姿态来自 RobotCMDSetRobotPose 的真实反馈
}

/** 保留参考工程的自主决策发送节点，等待实际裁判模块取走请求。 */
void Sentry_adec_cmd_Send(void) {
    // 本工程没有 Sentry_ADEC_Send。保留原来的 500ms 发送节点，
    // 将待发送请求交给 RobotCMDTakeMatchRequest，由实际裁判模块发送。
    if (sentry_request_pending && HAL_GetTick()-sentry_last_timer >= 500U) {
        sentry_request_ready = true;
        sentry_last_timer = HAL_GetTick();
    }
}

/** 在受击保持帧数耗尽后清除标志和方向；帧数递减发生在 USB 提交成功之后。 */
void armor_hart_handler(void) {
    // V4.0.0 规定受击保持 10 个反馈帧，按成功提交的 0x61 计数。
    if (hurt_frames_left == 0U) {
        ucs_normal_61_fed.is_hurt = 0;
        ucs_normal_61_fed.hurt_angle = 0;
    }
}

/* ---------------------------------------------------------------------------
 * 【模块 15】上位机反馈打包与发送调度
 * 说明：先把四个反馈帧的字段填好，再按各自周期调度发送；USB 每次只能提交一帧，
 *       因此用到期标志加轮转顺序，BUSY/FAIL 不清标志留待重试，每周期只提交一帧。
 * ------------------------------------------------------------------------- */
/** 保留参考工程四种反馈；封包、SUMCRC 和异步缓存均调用已封装的函数。 */
void Vision_fed_data(void) {
    const auto& yaw = Dyaw::Instance();
    ucs_season_60_fed.Xpitch_Dyaw_angle = gimbal_fetch_data.Xpitch*DEGREE_2_RAD;
    ucs_season_60_fed.Xyaw_Dyaw = -gimbal_fetch_data.Xyaw*DEGREE_2_RAD;
    ucs_season_60_fed.Dyaw_w_angle = yaw.GetData().world_yaw;
    ucs_season_60_fed.offset_angle = -chassis_ctrl_buff.offset_angle_original*DEGREE_2_RAD;
    ucs_season_60_fed.speed_x = ucs_season_60_fed.speed_y = 0;
    if (robot_angle::Instance().IsChassisOnline()) {
        const float a = yaw.GetRelativeAngle(), c = std::cos(a), s = std::sin(a);
        // 当前底盘回传的是底盘坐标系 mm/s，先转大 yaw 坐标系，不能照抄参考车的缩放。
        ucs_season_60_fed.speed_x = (chassis_fetch_data.rec_vx*c+chassis_fetch_data.rec_vy*s)*0.001f;
        ucs_season_60_fed.speed_y = (-chassis_fetch_data.rec_vx*s+chassis_fetch_data.rec_vy*c)*0.001f;
    }
    if (imu_data.valid && HAL_GetTick()-imu_data.sample_tick <= 100U) {
        ucs_season_60_fed.speed_w = yaw.GetData().world_yaw_speed;
        // 参考车 166.14deg 是其安装角，不能照搬到本车；使用本板实际 roll/pitch 旋转。
        const float cp = std::cos(imu_data.pitch_rad), sp = std::sin(imu_data.pitch_rad);
        const float cr = std::cos(imu_data.roll_rad), sr = std::sin(imu_data.roll_rad);
        ucs_season_60_fed.accel_x = cp*imu_data.accel_mps2[0]+sp*sr*imu_data.accel_mps2[1]+sp*cr*imu_data.accel_mps2[2];
        ucs_season_60_fed.accel_y = cr*imu_data.accel_mps2[1]-sr*imu_data.accel_mps2[2];
    } else {
        ucs_season_60_fed.speed_w = 0;
        ucs_season_60_fed.accel_x = ucs_season_60_fed.accel_y = 0;
    }

    if (!std::isfinite(ucs_season_60_fed.accel_x) ||
    !std::isfinite(ucs_season_60_fed.accel_y)) {
        ucs_season_60_fed.accel_x = 0.0f;
        ucs_season_60_fed.accel_y = 0.0f;
    }

    switch (chassis_ctrl_buff.chassis_mode_send) {
    case CHASSIS_FOLLOW_GIMBAL_YAW: ucs_normal_61_fed.chassis_mode = USB_GPS_CHASSIS_FOLLOW; break;
    case CHASSIS_ROTATE: ucs_normal_61_fed.chassis_mode = USB_GPS_CHASSIS_SPIN; break;
    case CHASSIS_NO_FOLLOW: ucs_normal_61_fed.chassis_mode = USB_GPS_CHASSIS_SEPARATE; break;
    default: break; // 协议无零力编码，和参考工程一样保留上次模式
    }
    if (gimbal_ctrl_buff.sentry_mode != ZERO_MODE)
        ucs_normal_61_fed.gimbal_mode = gimbal_ctrl_buff.sentry_mode == SNAK_MODE ? USB_GPS_GIMBAL_SCAN : USB_GPS_GIMBAL_AIM;

    // 参考 USBTransmit 可拼包，USB_GPS 每次只发一帧，因此到期帧轮转发送、BUSY 留待重试。
        // 0x64：反馈遥控器拨杆状态。
    // 每次先清零，button2~5 暂未使用；遥控器离线时也全部发 0。
    ucs_remote_64_fed = {};
    if (remote_online) {
        const auto& sw = rc_data.switch_position;

        const bool a_high =sw[FSi6XConfig::SWA] == FSi6XConfig::SWITCH_HIGH;
        const bool b_high =sw[FSi6XConfig::SWB] == FSi6XConfig::SWITCH_HIGH;
        const bool d_high =sw[FSi6XConfig::SWD] == FSi6XConfig::SWITCH_HIGH;

        ucs_remote_64_fed.button0 = a_high ? 1U : 0U;
        ucs_remote_64_fed.button1 = b_high ? 1U : 0U;
        ucs_remote_64_fed.button2 =sw[FSi6XConfig::SWC] == FSi6XConfig::SWITCH_HIGH ? 1U : 0U;
        ucs_remote_64_fed.button6 = (a_high && d_high) ? 1U : 0U;
    }

    // 五种反馈共用原来的 USB 发送调度。
    // 0x60/61/62/63 保持 400/100/10/1Hz，0x64 按 V4.1.0 为 1Hz。
    constexpr uint8_t feedback_count = 5U;

    static uint32_t last_tick = HAL_GetTick();
    static uint32_t phase[feedback_count]{};
    static bool pending[feedback_count]{};
    static uint8_t next_slot = 0;

    // 单位为 0.5ms，依次对应 0x60、0x61、0x62、0x63、0x64。
    const uint32_t periods[feedback_count] = {
        5U, 20U, 200U, 2000U, 2000U
    };

    const uint32_t now = HAL_GetTick();
    const uint32_t elapsed = now - last_tick;
    last_tick = now;

    for (uint8_t i = 0; i < feedback_count; ++i) {
        const uint64_t total =
            phase[i] + static_cast<uint64_t>(elapsed) * 2U;

        if (total >= periods[i]) {
            pending[i] = true;
        }

        phase[i] = static_cast<uint32_t>(total % periods[i]);
    }

    // if (!referee_received) pending[2] = false;
    // if (!radar_received) pending[3] = false;
    pending[1] = false; // 暂停 0x61
    pending[2] = false; // 暂停 0x62
    pending[3] = false; // 暂停 0x63

    for (uint8_t n = 0; n < feedback_count; ++n) {
        const uint8_t slot = (next_slot + n) % feedback_count;
        if (!pending[slot]) continue;

        uint8_t status = USBD_FAIL;

        switch (slot) {
        case 0:
            status = USB_GPS_SendRealTime(&ucs_season_60_fed);
            break;

        case 1:
            status = USB_GPS_SendNonRealTime(&ucs_normal_61_fed);
            break;

        case 2:
            status = USB_GPS_SendMatchStatus(&ucs_game_62_fed);
            break;

        case 3:
            status = USB_GPS_SendRadar(&ucs_location_63_fed);
            break;

        case 4:
            status = USB_GPS_SendRemote(&ucs_remote_64_fed);
            break;
        }

        if (status == USBD_OK) {
            pending[slot] = false;
            next_slot = (slot + 1U) % feedback_count;

            if (slot == 1U && hurt_frames_left != 0U) {
                --hurt_frames_left;
            }
        }

        // BUSY/FAIL 保留待发送标志，下次重试；每次最多提交一帧。
        return;
    }
}

void RobotNavigationControlStep(void)
{
    static bool was_host_mode = false;
    // static uint32_t entry_gimbal_tick = 0U;
    static uint32_t entry_chassis_tick = 0U;

    I6xControl::UpdateInput();
    auto& input = I6xControl::GetState();
    const auto& sw = input.rc.switch_position;

    const bool host_mode = input.rc.is_online &&
        sw[FSi6XConfig::SWC] == FSi6XConfig::SWITCH_HIGH;
    const bool entered_host_mode = host_mode && !was_host_mode;

    if (host_mode != was_host_mode) {
        input.dyaw_tracking = false;
    }
    was_host_mode = host_mode;

    if (!host_mode) {
        DyawControlTaskStep();
        ChassisI6xRemoteTaskStep();
        FoldI6xRemoteTaskStep();
        ShootI6xRemoteTaskStep();
        return;
    }

    Shoot::Instance().UpdateI6xRemote(input.rc, false, input.dt);
    FoldI6xRemoteTaskStep(false);
    const auto& host = vision_data;
    const auto& move = host.chassis_cmd;

    const bool estop =
        sw[FSi6XConfig::SWA] == FSi6XConfig::SWITCH_HIGH &&
        sw[FSi6XConfig::SWD] == FSi6XConfig::SWITCH_HIGH;

    // 进入 MID 或急停解除后，要求收到新的 0x11。
    if (entered_host_mode || estop) {
        entry_chassis_tick = host.last_chassis_rx_ms;
    }

    auto& yaw = Dyaw::Instance();
    if (!yaw.IsRobotControlInitialized()) {
        yaw.InitRobotControl();
    }
    const FSi6XConfig::Output neutral_rc{};
    yaw.UpdateI6xRemote(neutral_rc, false, input.imu, input.dt);
    yaw.RunControl();

    auto& chassis = robot_angle::Instance();
    chassis.Update(input.imu);

    //上位机控制底盘的安全检查，超时或异常则不输出底盘命令
    constexpr uint32_t timeout_ms = 100U;
    constexpr float max_speed = 3.0f; // 保留当前台架限速，m/s



    const uint32_t now = HAL_GetTick();
    const float relative_yaw = yaw.GetRelativeAngle(); // 云台相对底盘的实测角，rad
    const bool relative_yaw_valid =
        yaw.IsOnline() && std::isfinite(relative_yaw);



    const bool mode_valid =
        move.chassis_mode <= USB_GPS_CHASSIS_SEPARATE;
    const bool follow_angle_valid =
        move.chassis_mode != USB_GPS_CHASSIS_FOLLOW ||
        std::isfinite(move.follow_gimbal_angle);

    const bool chassis_run =
        input.run && !estop &&
        host.chassis_id != 0U &&
        host.last_chassis_rx_ms != entry_chassis_tick &&
        now - host.last_chassis_rx_ms <= timeout_ms &&
        chassis.IsChassisOnline() && relative_yaw_valid &&
        std::isfinite(move.vx) && std::isfinite(move.vy) &&
        mode_valid && follow_angle_valid;

    Chassis_Ctrl_Cmd_s cmd{};
    cmd.chassis_mode = CHASSIS_NO_FOLLOW;
    cmd.loader_mode = LOAD_STOP;

    if (relative_yaw_valid)
    {
        // 真实编码器差角，CAN 单位为 0.01°。
        cmd.offset_angle = static_cast<int16_t>(
            std::lround(relative_yaw * RAD_2_DEGREE * 100.0f));
    }

    if (chassis_run)
    {
        cmd.vx = static_cast<int16_t>(
            std::clamp(move.vx, -max_speed, max_speed) * 1000.0f);
        cmd.vy = static_cast<int16_t>(
            std::clamp(move.vy, -max_speed, max_speed) * 1000.0f);

        switch (move.chassis_mode)
        {
            case USB_GPS_CHASSIS_FOLLOW:
            {
                constexpr float two_pi = 2.0f * PI;
                constexpr float follow_kp = 3.0f;
                constexpr float max_follow_speed = 4.0f; // rad/s
                constexpr float follow_deadband = 0.04f; // rad

                const float target = std::remainder(
                    move.follow_gimbal_angle, two_pi);

                // 实测是云台相对底盘，目标是底盘相对云台。
                const float error = std::remainder(
                    relative_yaw + target, two_pi);

                if (std::fabs(error) > follow_deadband)
                {
                    const float omega = std::clamp(
                        follow_kp * error,
                        -max_follow_speed,
                         max_follow_speed);

                    cmd.wz = static_cast<int16_t>(
                        std::lround(omega * 100.0f));
                }
                break;
            }

            case USB_GPS_CHASSIS_SPIN:
                // 复用当前遥控小陀螺的转速设定。
                cmd.wz = static_cast<int16_t>(
                    std::lround(I6xControl::kSpinSpeed * 100.0f));
                break;

            case USB_GPS_CHASSIS_SEPARATE:
                cmd.wz = 0;
                break;
        }
    }

    chassis.SendChassisCommand(cmd);
}

/* ---------------------------------------------------------------------------
 * 【模块 16】主任务调度
 * 说明：每周期固定顺序 取数 -> 生成中间命令 -> 校验/急停 -> 发布 -> 反馈；
 *       后段依赖前段的中间量（如偏角必须先于底盘转换），不要随意调整次序。
 * ------------------------------------------------------------------------- */
/** 主流程顺序直接沿用参考工程。 */
void RobotCMDTask(void) {
    // if (!initialized) RobotCMDInit();
    // const uint32_t now = HAL_GetTick();
    // cmd_dt = std::min<uint32_t>(now-last_cmd_tick, 20U)*0.001f; // ms -> s，并限制暂停后的补积分步长
    // last_cmd_tick = now;
    USB_GPS_GetCtrlData(vision_recv_data, 0U); // 原子取快照并清除协议层更新标志
    FetchFeedback(); // 更新遥控、IMU、云台偏角和底盘实际反馈
    // Sentry_adec_Handler(); // 同步实际哨兵姿态
    // gimbal_cmd_send.is_enable4310 = 1; // 本轮先提出许可，后续急停/就绪检查仍可禁止输出
    // robot_ctrl(); // 按当前控制源生成中间命令
    // ref_energy_handler(); // 应用现有裁判反馈与发射保护
    // GimbalBuff_Handler(); // 生成自瞄/扫描目标
    CalcOffsetAngle(); // 取得实际偏角，先于底盘命令转换
    // ChassisBuff_Handler(); // 将中间速度、偏角和模式转成本工程 CAN 格式
    // EmergencyHandler(); // 在任何发布之前统一处理急停与限位
    // // Sentry_adec_cmd_Send(); // 到 500ms 节点时开放待购买请求
    // PublishCommands(); // 更新 Dyaw 目标并调用板间底盘命令发送
    // ++gimbal_cmd_send.cmd_cnt; // 最终云台命令序号，便于执行模块观察更新
    // armor_hart_handler(); // 清除已经发送满 10 帧的受击标志
    Vision_fed_data(); // 最后按各自周期提交上位机反馈
}





/* ---------------------------------------------------------------------------
 * 【模块 17】对外接口
 * 说明：Get* 返回本层缓存的只读引用，不能跨周期无锁读取；Set* 是外部反馈的唯一
 *       入口，负责过滤非法值并记录更新时间；Take* 只在满足全部条件时交出一次请求。
 * ------------------------------------------------------------------------- */
// 返回本层缓存的只读引用；外部使用时须和任务持有同一把控制锁，不能跨周期无锁读取。
const RobotCMD_GimbalCmd_s& RobotCMDGetGimbalCommand() { return gimbal_cmd_send; }
const RobotCMD_FunctionCmd_s& RobotCMDGetFunctionCommand() { return func_cmd_send; }
const Chassis_Ctrl_Cmd_s& RobotCMDGetChassisCommand() { return chassis_cmd_send; }
uint8_t RobotCMDGetRequestedPose() { return sentry_requested_pose; }


/** 实际小云台/升降反馈入口：过滤无效浮点数，不改变大 yaw 反馈。 */
void RobotCMDSetGimbalFeedback(float Xyaw_deg, float Xpitch_deg) {
    if (!std::isfinite(Xyaw_deg)||!std::isfinite(Xpitch_deg)) return;
    gimbal_fetch_data.Xyaw = Xyaw_deg;
    gimbal_fetch_data.Xpitch = Xpitch_deg;
}


/** 接收已经确认的实际姿态，只接受 V4.0.0 的移动/攻击/防御编码。 */
void RobotCMDSetRobotPose(uint8_t actual_pose) {
    if (actual_pose <= USB_GPS_POSE_DEFEND) robot_pose = actual_pose;
}


/** 复制外部已经整理好的赛事字段，并记录更新时间供比赛门控和发射保护使用。 */
void RobotCMDSetMatchFeedback(const USB_GPS_Send_62_MatchStatus_s& feedback) {
    ucs_game_62_fed = feedback;
    referee_received = true;
    last_referee_tick = HAL_GetTick();
}


/** 保存双方已约定编码的 6 字节雷达载荷；不在此重新解释协议歧义字段。 */
void RobotCMDSetRadarFeedback(const USB_GPS_Send_63_Radar_s& feedback) {
    ucs_location_63_fed = feedback;
    radar_received = true;
}


/** 新受击事件重新装载 10 帧保持计数，方向直接使用协议原始量化值。 */
void RobotCMDNotifyHit(int8_t raw_hurt_angle) {
    ucs_normal_61_fed.hurt_angle = raw_hurt_angle;
    ucs_normal_61_fed.is_hurt = 1;
    hurt_frames_left = 10;
}


/** 满足自主控制、遥控在线、命令未超时等条件时，交出一次购买请求并清除待取标志。 */
bool RobotCMDTakeMatchRequest(USB_GPS_MatchCmd_s& request) {
    if (!sentry_request_ready || ctrl_mode != UC_Ctrl || robot_state != ROBOT_READY ||
        !remote_online || ucs_timeout.match_offline ||
        HAL_GetTick()-vision_recv_data->last_match_rx_ms > UC_TIMEOUT_MS) return false;
    request = sentry_adec_cmd;
    sentry_request_ready = sentry_request_pending = false;
    return true;
}
