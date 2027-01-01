 #include "USB_GPS.h"
#include "usbd_cdc_if.h"
#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(float) == 4, "Protocol requires float32"); // 编译期检查 Protocol requires float32，防止对齐改变线上布局
_Static_assert(sizeof(USB_GPS_Recv_10_GimbalCtrl_s) == 16, "0x10 frame size");
_Static_assert(sizeof(USB_GPS_Recv_11_ChassisCtrl_s) == 16, "0x11 frame size");
_Static_assert(sizeof(USB_GPS_Recv_12_MatchCtrl_s) == 6, "0x12 frame size");
_Static_assert(sizeof(USB_GPS_Send_60_RealTime_s) == 39, "0x60 frame size");
_Static_assert(sizeof(USB_GPS_Send_61_NonRealTime_s) == 9, "0x61 frame size");
_Static_assert(sizeof(USB_GPS_Send_62_MatchStatus_s) == 8, "0x62 frame size");
_Static_assert(sizeof(USB_GPS_Send_63_Radar_s) == 9, "0x63 frame size");
_Static_assert(offsetof(USB_GPS_Recv_10_GimbalCtrl_s, target_Xyaw) == 3, "0x10 float offset");
_Static_assert(offsetof(USB_GPS_Recv_10_GimbalCtrl_s, Xpitch_range) == 7, "0x10 pitch offset");
_Static_assert(offsetof(USB_GPS_Recv_10_GimbalCtrl_s, Dyaw_speed_angle_w) == 11, "0x10 big yaw offset");
_Static_assert(offsetof(USB_GPS_Recv_10_GimbalCtrl_s, checksum) == 15, "0x10 checksum offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, speed_x) == 18, "0x60 float offset");
_Static_assert(offsetof(USB_GPS_Send_61_NonRealTime_s, bullet_speed) == 4, "0x61 float offset");
_Static_assert(offsetof(USB_GPS_Recv_11_ChassisCtrl_s,  chassis_Dyaw_angle) == 3, "V4 base_angle offset");
_Static_assert(offsetof(USB_GPS_Recv_11_ChassisCtrl_s, speed_x) == 7, "V4 speed_x offset");
_Static_assert(offsetof(USB_GPS_Recv_11_ChassisCtrl_s, speed_y) == 11, "V4 speed_y offset");
_Static_assert(offsetof(USB_GPS_Recv_11_ChassisCtrl_s, checksum) == 15, "V4 checksum offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, Xpitch_Dyaw_angle) == 2, "V4 pitch offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, Xyaw_Dyaw) == 6, "V4 small_yaw offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, Dyaw_w_angle) == 10, "V4 big_yaw offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, offset_angle) == 14, "V4 offset_angle offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, speed_y) == 22, "V4 speed_y offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, speed_w) == 26, "V4 speed_w offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, accel_x) == 30, "V4 accel_x offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, accel_y) == 34, "V4 accel_y offset");
_Static_assert(offsetof(USB_GPS_Send_60_RealTime_s, checksum) == 38, "V4 checksum offset");
_Static_assert(sizeof(USB_GPS_Send_64_Remote_s) == 4,"0x64 frame size");
_Static_assert(offsetof(USB_GPS_Send_64_Remote_s, checksum) == 3,"0x64 checksum offset");

extern USBD_HandleTypeDef hUsbDeviceHS; //创建USB HS设备句柄

static uint8_t *usb_rx_buffer; // 保存 CDC 提供的实际接收缓存地址
static uint8_t rx_buffer[USB_GPS_RX_BUFFER_SIZE]; // 环形缓存隔离 USB 中断接收与任务解析
static volatile uint16_t rx_head; // 下一字节写入位置，USB 接收路径更新
static volatile uint16_t rx_tail; // 下一字节读取位置，协议任务更新
static volatile uint8_t rx_discontinuity; // 标记溢出造成的字节流断点，通知任务清理残帧
static uint8_t frame_buffer[USB_GPS_MAX_RECV_SIZE]; // 拼接一帧待校验的数据，容量 17 字节
static uint16_t frame_length; // 待解析帧缓存中已有的有效字节数
/* CDC 异步发送期间不可改变；不能使用函数栈上的临时数组。 */
static uint8_t tx_buffer[USB_GPS_MAX_SEND_SIZE]; // 持久发送缓存，在 CDC 传输完成前保持不变
static USB_GPS_Ctrl_s ctrl_data; // 保存最新解包命令及各类命令更新标志
static USB_GPS_Statistics_s statistics; // 保存接收校验、重新同步和溢出统计


// 计算 V4.1.0 的逐字节累加校验和
uint8_t USB_GPS_CalculateChecksum(const uint8_t *data, uint16_t length)
{
    uint8_t sum = 0; // 从零开始累加，uint8_t 转换保留最低 8 位
    if (data == NULL) return 0; // 空指针不参与读取，返回零校验值
    for (uint16_t i = 0; i < length; ++i) sum = (uint8_t)(sum + data[i]); // 累加指定数量的原始字节，不按 float 数值相加
    return sum; // 返回与协议 SUMCRC 字节一致的结果
}


// 将一批原始接收字节安全地存入环形缓存
void USB_GPS_Receive(const uint8_t *data, uint16_t length)
{
    if (data == NULL || length == 0) return; // 忽略空缓存或没有数据的接收事件

    uint32_t primask = __get_PRIMASK(); // 保存调用前的全局中断屏蔽状态
    __disable_irq(); // 进入短临界区，避免中断与任务同时修改共享状态
    uint16_t used = (uint16_t)((rx_head + USB_GPS_RX_BUFFER_SIZE - rx_tail) % USB_GPS_RX_BUFFER_SIZE); // 按环形下标计算当前未消费的字节数
    if (length > USB_GPS_RX_BUFFER_SIZE - 1u - used) { // 保留一个空位；空间不足时执行溢出恢复
        /* 溢出是字节流断点，丢弃旧队列和残帧，避免拼接断点两侧的数据。 */
        statistics.overflow_count++; // 记录一次接收缓存空间不足
        statistics.discarded_bytes += used; // 计入溢出时丢弃的旧队列数据
        rx_head = rx_tail = 0; // 同时复位读写位置，将接收队列置空
        rx_discontinuity = 1; // 通知解析任务不能继续沿用溢出前的残帧
    }
    if (length >= USB_GPS_RX_BUFFER_SIZE) { // 单次输入超过可用容量时整批丢弃
        statistics.discarded_bytes += length; // 累计这批无法放入缓存的字节数
        __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
        return; // 结束当前处理分支
    }
    for (uint16_t i = 0; i < length; ++i) { // 依次将收到的原始字节写入环形缓存
        rx_buffer[rx_head] = data[i]; // 复制当前字节，避免 USB 底层复用缓存后数据失效
        rx_head = (uint16_t)((rx_head + 1u) % USB_GPS_RX_BUFFER_SIZE); // 写下标前移，到缓存末尾后回绕
    }
    __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
}

// 适配工程现有的 USBCallback 接收回调签名
static void DecodeUSB_GPS(uint16_t receive_length)
{
    USB_GPS_Receive(usb_rx_buffer, receive_length); // 中断内只缓存实际收到的字节，不执行控制逻辑
}


// 初始化协议模块并安装 CDC 接收回调
void USB_GPS_Init(void)
{
    uint32_t primask = __get_PRIMASK(); // 保存调用前的全局中断屏蔽状态
    __disable_irq(); // 进入短临界区，避免中断与任务同时修改共享状态
    rx_head = rx_tail = 0; // 同时复位读写位置，将接收队列置空
    rx_discontinuity = 0; // 清除字节流断点标志
    frame_length = 0; // 丢弃初始化前残留的半帧
    memset(&ctrl_data, 0, sizeof(ctrl_data)); // 清空控制数据、更新标志和时间戳
    memset(&statistics, 0, sizeof(statistics)); // 清空接收诊断计数
    usb_rx_buffer = CDCInitRxbufferNcallback(NULL, DecodeUSB_GPS); // 注册接收回调并保存 CDC 接收缓存，不占用发送完成回调
    __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
}

// 根据上位机命令类型确定固定帧长
static uint16_t GetReceiveFrameLength(uint8_t type)
{
    switch (type) { // 按协议中的接收帧类型分支
    case USB_GPS_CMD_GIMBAL_CTRL:  return sizeof(USB_GPS_Recv_10_GimbalCtrl_s); // 0x10：帧头 2 字节、数据 13 字节、校验 1 字节
    case USB_GPS_CMD_CHASSIS_CTRL: return sizeof(USB_GPS_Recv_11_ChassisCtrl_s); // 0x11：帧头 2 字节、数据 13 字节、校验 1 字节
    case USB_GPS_CMD_MATCH_CTRL:   return sizeof(USB_GPS_Recv_12_MatchCtrl_s); // 0x12：帧头 2 字节、数据 3 字节、校验 1 字节
    default: return 0; // 未知类型返回零，不沿用上一帧长度
    }
}

static uint8_t ReverseBits8(uint8_t value);

// 将已校验完整帧映射为默认对齐的业务控制数据
static void ProcessControlFrame(const uint8_t *frame)
{
    uint32_t now = HAL_GetTick(); // 记录本次有效命令到达解析层的毫秒时间
    switch (frame[1]) { // 按完整帧的第二字节选择命令处理路径
    case USB_GPS_CMD_GIMBAL_CTRL: { // 处理 0x10 云台和开火控制
        USB_GPS_Recv_10_GimbalCtrl_s command; // 声明与线上布局一致的云台命令临时结构
        memcpy(&command, frame, sizeof(command)); // 复制完整协议帧，避免直接将缓存强转为结构指针
        ctrl_data.gimbal_cmd.shoot_mode = command.shoot_mode; // 保存开火使能标志
        ctrl_data.gimbal_cmd.bull_freq = command.shoot_freq; // 保存连发弹频原始值，业务层负责约束执行范围
        /* V4.1.0 的 0x10 只携带 AimYaw/AimPitch，不再携带 gimbal_mode；
         * 该帧按目标角控制数据解释。 */
        ctrl_data.gimbal_cmd.gimbal_mode = USB_GPS_GIMBAL_AIM;
        ctrl_data.gimbal_cmd.Dyaw_mode = command.Dyaw_mode; // 保存大 yaw 的速度或角度控制模式
        ctrl_data.gimbal_cmd.gimbal_aim.Xyaw_aim = command.target_Xyaw; // 更新小 yaw 目标角度
        ctrl_data.gimbal_cmd.gimbal_aim.Xpitch_aim = command.Xpitch_range; // 更新 pitch 目标角度
        ctrl_data.gimbal_id = 1; // 标记有新的云台目标命令
        if (command.Dyaw_mode == USB_GPS_BIG_YAW_SPEED) // 大 yaw 为速控时使用角速度解释共用字段
            ctrl_data.gimbal_cmd.Dyaw.Dyaw_wz = command.Dyaw_speed_angle_w; // 保存大 yaw 目标角速度，rad/s
        else // 大 yaw 为位控时切换为世界坐标系角度解释
            ctrl_data.gimbal_cmd.Dyaw.Dyaw_angle = command.Dyaw_speed_angle_w; // 保存大 yaw 目标角度，rad
        ctrl_data.last_gimbal_rx_ms = now; // 只在收到有效云台帧时更新云台超时计时基准
        break; // 结束当前分支或循环，不继续落入后续路径
    }
    case USB_GPS_CMD_CHASSIS_CTRL: { // 处理 0x11 底盘移动和姿态控制
        USB_GPS_Recv_11_ChassisCtrl_s command; // 声明与线上布局一致的底盘命令临时结构
        memcpy(&command, frame, sizeof(command)); // 复制完整协议帧，避免直接将缓存强转为结构指针
        const uint8_t raw_data0 = frame[2];
        // 底盘模式在线上占 bit7~6，先交换该字段内的两位（例如 0x80 -> 0x40）。
        const uint8_t swapped_data0 = (uint8_t)((raw_data0 & 0x3FU) |
                                               ((raw_data0 & 0x80U) >> 1) |
                                               ((raw_data0 & 0x40U) << 1));
        const uint8_t data0 = ReverseBits8(swapped_data0); // 校验通过后，只对 data0 调整位序
        ctrl_data.chassis_cmd.chassis_mode = (uint8_t)(data0 & 0x03U); // bit0~1：底盘模式
        ctrl_data.chassis_cmd.robot_pose = (uint8_t)((data0 >> 2) & 0x03U); // bit2~3：哨兵姿态
        ctrl_data.chassis_cmd.follow_gimbal_angle = command.chassis_Dyaw_angle; // 保存底盘相对于大 yaw 的跟随角度
        ctrl_data.chassis_cmd.vx = command.speed_x; // 保存 X 方向目标速度，m/s
        ctrl_data.chassis_cmd.vy = command.speed_y; // 保存 Y 方向目标速度，m/s
        ctrl_data.last_chassis_rx_ms = now; // 更新底盘命令的独立超时时间戳
        ctrl_data.chassis_id = 1; // 标记底盘命令有更新
        break; // 结束当前分支或循环，不继续落入后续路径
    }
    case USB_GPS_CMD_MATCH_CTRL: { // 处理 0x12 赛事交互，仅保存不执行购买动作
        USB_GPS_Recv_12_MatchCtrl_s command; // 声明与线上布局一致的赛事命令临时结构
        memcpy(&command, frame, sizeof(command)); // 复制完整协议帧，避免直接将缓存强转为结构指针
        ctrl_data.game_its_cmd.is_buy_pill = command.buy_ammo; // 保存弹丸购买申请标志
        ctrl_data.game_its_cmd.buy_pill = command.ammo_to_buy; // 保存待购买总量，避免在通信层误当每帧增量
        ctrl_data.last_match_rx_ms = now; // 更新赛事交互命令的独立时间戳
        ctrl_data.game_ite_id = 1; // 标记赛事交互命令有更新
        break; // 结束当前分支或循环，不继续落入后续路径
    }
    default: break; // 保留默认分支，不处理未定义类型
    }
    statistics.valid_frames++; // 累计一帧已校验并解包的有效命令
}

// 移除帧缓存前部已处理或已判定无效的字节
static void DiscardFrameBytes(uint16_t length)
{ // 开始当前函数或语句块
    frame_length -= length; // 扣除本次移除的字节数
    memmove(frame_buffer, frame_buffer + length, frame_length); // 将剩余字节前移，支持重叠区域并保留后续帧头
}


// 在单个任务中消费队列并处理拆包、粘包和错误重同步
void USB_GPS_Task(void)
{
    for (;;) {
        uint32_t primask = __get_PRIMASK(); // 保存调用前的全局中断屏蔽状态
        __disable_irq(); // 进入短临界区，避免中断与任务同时修改共享状态
        if (rx_discontinuity) { // 发现接收溢出导致的断点时先清理解析残帧
            statistics.discarded_bytes += frame_length; // 将断点前无法继续拼接的残帧计入丢弃统计
            frame_length = 0; // 丢弃溢出前的半帧，避免跨断点拼接命令
            rx_discontinuity = 0; // 清除字节流断点标志
        }
        if (rx_tail == rx_head) { // 读写位置相同表示当前没有待解析数据
            __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
            return;
        }
        uint8_t byte = rx_buffer[rx_tail]; // 取出接收队列中的下一个字节
        rx_tail = (uint16_t)((rx_tail + 1u) % USB_GPS_RX_BUFFER_SIZE); // 读取位置前移并在末尾回绕，释放一个缓存位置

        frame_buffer[frame_length++] = byte; // 向残帧追加一个字节；每轮解析确保容量不超过最长帧
        while (frame_length > 0) { // 持续检查当前残帧，直到数据不足或缓存清空
            if (frame_buffer[0] != USB_GPS_PACKET_HEAD) { // 首字节不是 0x55，说明是噪声或错位数据
                statistics.discarded_bytes++; // 累计本次重新同步丢弃的一个字节
                DiscardFrameBytes(1); // 仅移除首字节，避免丢失后方可能存在的有效帧
                continue; // 从新的首字节重新检查帧头和类型
            }
            if (frame_length < 2) break; // 仅有帧头时等待下一批数据补齐命令类型
            uint16_t expected = GetReceiveFrameLength(frame_buffer[1]); // 根据当前命令类型确定本帧需要的总字节数
            if (expected == 0) { // 未知类型无法确定帧长，按错位数据重新同步
                statistics.unknown_types++; // 记录一次未知类型，便于定位协议版本不一致
                statistics.discarded_bytes++; // 累计本次重新同步丢弃的一个字节
                DiscardFrameBytes(1); // 仅移除首字节，避免丢失后方可能存在的有效帧
                continue; // 从新的首字节重新检查帧头和类型
            }
            if (frame_length < expected) break; // 半帧保留到下一次 USB 接收
            if (USB_GPS_CalculateChecksum(frame_buffer, expected - 1u) != frame_buffer[expected - 1u]) { // 比较前面所有字节的累加和与最后一个校验字节
                statistics.checksum_errors++; // 记录一次完整候选帧的校验失败
                statistics.discarded_bytes++; // 累计本次重新同步丢弃的一个字节
                DiscardFrameBytes(1); // 逐字节重新同步，保留坏包内可能存在的下一帧头
                continue; // 从新的首字节重新检查帧头和类型
            }
            ProcessControlFrame(frame_buffer); // 校验通过后才更新业务命令；本轮临界区也保护快照一致性
            DiscardFrameBytes(expected); // 移除已经处理的完整帧，继续处理剩余字节
        }
        __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
    }
}


// 原子读取最新控制快照，并按需消费更新标志
void USB_GPS_GetCtrlData(USB_GPS_Ctrl_s *data, uint8_t clear_flags)
{
    if (data == NULL) return; // 调用方未提供输出对象时直接返回
    uint32_t primask = __get_PRIMASK(); // 保存调用前的全局中断屏蔽状态
    __disable_irq(); // 进入短临界区，避免中断与任务同时修改共享状态
    *data = ctrl_data;
    if (clear_flags) { // 调用方请求消费更新状态时，仅清除标志而保留最新命令
        ctrl_data.gimbal_id = 0; // 清除云台更新标志，下次有效帧会重新置位
        ctrl_data.chassis_id = 0; // 清除底盘更新标志，下次有效帧会重新置位
        ctrl_data.game_ite_id = 0; // 清除赛事交互更新标志，下次有效帧会重新置位
    }
    __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
}



void USB_GPS_GetStatistics(USB_GPS_Statistics_s *data)
{ // 开始当前函数或语句块
    if (data == NULL) return; // 调用方未提供输出对象时直接返回
    uint32_t primask = __get_PRIMASK(); // 保存调用前的全局中断屏蔽状态
    __disable_irq(); // 进入短临界区，避免中断与任务同时修改共享状态
    *data = statistics;
    __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
}

// 反转一个字节内的位顺序：bit0<->bit7、bit1<->bit6 等。
static uint8_t ReverseBits8(uint8_t value)
{
    value = (uint8_t)(((value & 0xF0U) >> 4) | ((value & 0x0FU) << 4));
    value = (uint8_t)(((value & 0xCCU) >> 2) | ((value & 0x33U) << 2));
    value = (uint8_t)(((value & 0xAAU) >> 1) | ((value & 0x55U) << 1));
    return value;
}

// 为三类反馈统一完成持久缓存拷贝、封包和异步发送
static uint8_t SendFeedbackFrame(const void *data, uint16_t length, uint8_t type)
{ // 开始当前函数或语句块
    if (data == NULL || length > sizeof(tx_buffer)) return USBD_FAIL; // 拒绝空数据和超过内部发送缓存的帧
    uint32_t primask = __get_PRIMASK(); // 保存调用前的全局中断屏蔽状态
    __disable_irq(); // 进入短临界区，避免中断与任务同时修改共享状态
    USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData; // 获取 CDC 类状态，用于检查当前发送是否完成
    if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED || cdc == NULL) { // USB 未枚举完成或已断开时不能启动 CDC 传输
        __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
        return USBD_FAIL; // 返回发送失败，调用方可等待 USB 就绪后重试
    } // 结束当前函数或语句块
    if (cdc->TxState != 0) { // 上一帧仍在异步发送时保护其数据不被覆盖
        __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
        return USBD_BUSY; // 返回忙状态，调用方在后续调度周期重试
    } // 结束当前函数或语句块
    memcpy(tx_buffer, data, length); // 复制调用方结构体，允许其来源为临时局部变量
    tx_buffer[0] = USB_GPS_PACKET_HEAD; // 自动设置固定帧头 0x55，不依赖调用方填写
    tx_buffer[1] = type; // 自动设置本发送接口对应的反馈类型
    if (type == USB_GPS_DATA_NON_REAL) tx_buffer[2] &= 0xFCu; // 0x61 保留位为 bit0~1，发送前清零
    if (type == USB_GPS_DATA_REMOTE) tx_buffer[2] = ReverseBits8(tx_buffer[2]); // 0x64：只反转 data0 位序
    tx_buffer[length - 1u] = USB_GPS_CalculateChecksum(tx_buffer, length - 1u); // 计算并写入覆盖帧头、类型和全部数据的 SUMCRC
    uint8_t result = CDC_Transmit_HS(tx_buffer, length); // 向 USB 底层提交持久缓存，实际发送在函数返回后继续
    __set_PRIMASK(primask); // 恢复调用前中断状态，不误开启原本已屏蔽的中断
    return result; // 透传 USB 底层的成功、忙或失败状态
}


uint8_t USB_GPS_SendRealTime(const USB_GPS_Send_60_RealTime_s *data) // 发送 0x60 实时反馈，由调用方按建议 400Hz 调度
{
    return SendFeedbackFrame(data, sizeof(*data), USB_GPS_DATA_REAL_TIME); // 按 39 字节实时帧格式自动封包并发送
}

uint8_t USB_GPS_SendNonRealTime(const USB_GPS_Send_61_NonRealTime_s *data) // 发送 0x61 非实时反馈，由调用方按建议 100Hz 调度
{
    return SendFeedbackFrame(data, sizeof(*data), USB_GPS_DATA_NON_REAL); // 按 9 字节非实时帧格式自动封包并发送
}


uint8_t USB_GPS_SendMatchStatus(const USB_GPS_Send_62_MatchStatus_s *data) // 发送 0x62 赛事反馈，由调用方按建议 10Hz 调度
{
    return SendFeedbackFrame(data, sizeof(*data), USB_GPS_DATA_MATCH); // 按 8 字节赛事帧格式自动封包并发送
}

uint8_t USB_GPS_SendRadar(const USB_GPS_Send_63_Radar_s *data)
{
    return SendFeedbackFrame(data, sizeof(*data), USB_GPS_DATA_RADAR);
}

uint8_t USB_GPS_SendRemote(const USB_GPS_Send_64_Remote_s *data)
{
    return SendFeedbackFrame(data, sizeof(*data), USB_GPS_DATA_REMOTE);
}
