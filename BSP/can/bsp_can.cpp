//
// Created by LENOVO on 2026/9/5.
//

#include "bsp_can.h"
#include "bsp_dwt.h" // 需要 DWT 提供毫秒级时间戳

namespace bsp {

/* ----------------------- FdcanInstance 成员实现 ----------------------- */

/**
 * @brief 填充发送缓冲区并请求入队
 */
uint8_t FdcanInstance::Transmit(uint64_t timeout_us)
{
    // 发送队列可能因总线断线、无 ACK 或 Bus-Off 长时间保持满。
    // 这里使用 HAL tick 加有限自旋双重保护，避免控制任务永久卡在 CAN 发送处。
    const uint32_t start_tick = HAL_GetTick();
    const uint32_t timeout_ms = timeout_us == 0U
        ? 0U
        : static_cast<uint32_t>((timeout_us + 999U) / 1000U);
    uint32_t spin_count = 0U;

    // 等待 Tx FIFO/Queue 有空位，防止发送过快导致数据丢失
    while (HAL_FDCAN_GetTxFifoFreeLevel(can_handle) == 0)
    {
        if ((HAL_GetTick() - start_tick) >= timeout_ms ||
            ++spin_count >= 1000000U)
        {
            return 0; // 发送失败：超时
        }
    }

    // 将消息加入发送队列
    if (HAL_FDCAN_AddMessageToTxFifoQ(can_handle, &tx_conf, tx_buff) != HAL_OK)
    {
        return 0; // 发送失败：硬件忙
    }

    return 1;
}

void FdcanInstance::SetDLC(uint8_t length) {
    if (length > 8 || length == 0) while (1); // 错误处理：目前仅支持 1-8 字节
    //调用静态函数 BytesToDLC 将字节长度转换为 FDCAN 的 DLC 编码
    //然后赋值给 tx_conf.DataLength
    tx_conf.DataLength = BytesToDLC(length);
}

void FdcanInstance::SetID(uint32_t id) {
    tx_conf.Identifier = id;
}
uint32_t FdcanInstance::BytesToDLC(uint8_t bytes) {
    // FDCAN 的 DLC 编码在 0-8 字节时与数值对应（需位移到对应寄存器位置）
    // 这里的实现简化了逻辑，实际应根据 HAL 库定义进行映射
    //静态成员函数定义，使用 switch 将字节数映射到 HAL 定义的 DLC 常量（如 FDCAN_DLC_BYTES_8）
    //这些常量通常是枚举或宏定义
    switch (bytes) {
        case 0: return FDCAN_DLC_BYTES_0;
        case 1: return FDCAN_DLC_BYTES_1;
        case 2: return FDCAN_DLC_BYTES_2;
        case 3: return FDCAN_DLC_BYTES_3;
        case 4: return FDCAN_DLC_BYTES_4;
        case 5: return FDCAN_DLC_BYTES_5;
        case 6: return FDCAN_DLC_BYTES_6;
        case 7: return FDCAN_DLC_BYTES_7;
        case 8: return FDCAN_DLC_BYTES_8;
        default: return FDCAN_DLC_BYTES_8;
    }
}

//反向映射，将 DLC 编码转换回字节数。如果遇到非法值，返回 0。
uint8_t FdcanInstance::DLCToBytes(uint32_t dlc) {
    switch (dlc) {
        case FDCAN_DLC_BYTES_0: return 0;
        case FDCAN_DLC_BYTES_1: return 1;
        case FDCAN_DLC_BYTES_2: return 2;
        case FDCAN_DLC_BYTES_3: return 3;
        case FDCAN_DLC_BYTES_4: return 4;
        case FDCAN_DLC_BYTES_5: return 5;
        case FDCAN_DLC_BYTES_6: return 6;
        case FDCAN_DLC_BYTES_7: return 7;
        case FDCAN_DLC_BYTES_8: return 8;
        default: return 0;
    }
}

/* ----------------------- FdcanManager 成员实现 ----------------------- */

//构造函数初始化 current_idx_ 为 0，使用初始化列表。
//调用 bus_init_flag_.fill(false) 将 bus_init_flag_ 数组的所有元素设置为 false。
//bus_list_ = {&hfdcan1, &hfdcan2, &hfdcan3};
//使用初始化列表赋值，这里假设 hfdcan1、hfdcan2、hfdcan3 是在其他文件中定义的全局 FDCAN 句柄对象，取它们的地址存入数组。
FdcanManager::FdcanManager() : current_idx_(0) {
    bus_init_flag_.fill(false);
    // 这里根据实际硬件手动指定句柄
    bus_list_ = {&hfdcan1, &hfdcan2, &hfdcan3};
}

/**
 * @brief 注册新实例。此函数会自动管理硬件的开启状态。
 */
FdcanInstance* FdcanManager::Register(const FdcanConfig& config) {
    //检查实例数量是否超限，超限则死循环
    if (current_idx_ >= MAX_CAN_INSTANCES) while (1);

    // 检查是否 ID 冲突（在同一条总线上注册了两个相同的接收 ID）
    for (size_t i = 0; i < current_idx_; ++i) {
        if (instances_[i].rx_id == config.rx_id && instances_[i].can_handle == config.can_handle) {
            while (1);
        }
    }

    FdcanInstance& ins = instances_[current_idx_];

    // 初始化实例参数
    ins.mode = config.mode;
    ins.can_handle = config.can_handle;
    ins.tx_id = config.tx_id;
    ins.rx_id = config.rx_id;
    ins.can_module_callback = config.callback;
    ins.id = config.owner_id;

    // 预配置发送报文头
    ins.tx_conf.Identifier = config.tx_id;
    ins.tx_conf.IdType = FDCAN_STANDARD_ID;
    ins.tx_conf.TxFrameType = FDCAN_DATA_FRAME;
    ins.tx_conf.DataLength = FDCAN_DLC_BYTES_8;
    ins.tx_conf.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    ins.tx_conf.BitRateSwitch = (config.mode == FdcanMode::FD_mod) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
    ins.tx_conf.FDFormat = (config.mode == FdcanMode::FD_mod) ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
    ins.tx_conf.MessageMarker = 0;
    ins.tx_conf.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

    // 自动初始化相关的硬件总线
    ServiceInit(&ins);

    current_idx_++;
    return &ins;
}

/**
 * @brief 初始化 FDCAN 硬件。
 * @note 即使注册多个实例，每条总线也只会被初始化和启动一次。
 **/
HAL_StatusTypeDef FdcanManager::ServiceInit(FdcanInstance* instance) {
    uint8_t bus_idx = 255;
    for(uint8_t i = 0; i < MAX_BUS_NUM; ++i) {
        if(instance->can_handle == bus_list_[i])
        {
            bus_idx = i;
            break;
        }
    }

    if (bus_idx != 255 && !bus_init_flag_[bus_idx]) {
        // 1. 配置过滤器 (默认全通，靠软件分发)
        AddFilter(instance);

        // 2. 配置全局过滤器规则：拒绝不匹配的帧，拒绝远程帧
        HAL_FDCAN_ConfigGlobalFilter(bus_list_[bus_idx], FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

        // 3. 开启接收中断 (FIFO 0 和 FIFO 1)
        HAL_FDCAN_ActivateNotification(bus_list_[bus_idx], FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
        HAL_FDCAN_ActivateNotification(bus_list_[bus_idx], FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
        // 激活 Bus-Off (离线) 中断
        HAL_FDCAN_ActivateNotification(bus_list_[bus_idx], FDCAN_IT_BUS_OFF, 0);

        // 4. FD 模式特有的延时补偿
        if (instance->mode == FdcanMode::FD_mod) {
            HAL_FDCAN_EnableTxDelayCompensation(bus_list_[bus_idx]);
            HAL_FDCAN_ConfigTxDelayCompensation(bus_list_[bus_idx], 14, 14);
        }

        // 5. 启动物理总线
        HAL_FDCAN_Start(bus_list_[bus_idx]);
        bus_init_flag_[bus_idx] = true;
    }
    return HAL_OK;
}

/**
 * @brief 配置过滤器。默认配置为全通，以允许软件管理器根据 ID 分发报文。
 */
void FdcanManager::AddFilter(FdcanInstance* instance) {
    bspCanFilterTypeDef filter;
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0; // 默认数据入 FIFO 0
    filter.FilterID1 = 0;
    filter.FilterID2 = 0; // 掩码 0 表示接收所有 ID
    HAL_FDCAN_ConfigFilter(instance->can_handle, &filter);
}

/**
 * @brief 中断守护函数：负责将硬件 FIFO 中的数据拷贝到对应的软件实例，并触发回调。
 */
void FdcanManager::DaemonCallback(bspCanHandleTypeDef* handle, uint32_t fifo) {
    bspCanRxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    // 循环读取直到 FIFO 为空
    while (HAL_FDCAN_GetRxFifoFillLevel(handle, fifo)) {
        if (HAL_FDCAN_GetRxMessage(handle, fifo, &rx_header, rx_data) != HAL_OK)
            break;

        // 遍历查找谁订阅了这个 ID
        for (size_t i = 0; i < current_idx_; ++i) {
            if (handle == instances_[i].can_handle && rx_header.Identifier == instances_[i].rx_id) {
                if (instances_[i].can_module_callback) {
                    instances_[i].rx_len = FdcanInstance::DLCToBytes(rx_header.DataLength);
                    std::memcpy(instances_[i].rx_buff, rx_data, instances_[i].rx_len);
                    // 触发对应的回调解析函数
                    instances_[i].can_module_callback(&instances_[i]);
                }
                break; // 当前帧处理完成，继续清空 FIFO 中的后续反馈
            }
        }
    }
}

/**
 * @brief 错误中断守护函数：处理 Bus-Off 自动恢复
 */
void FdcanManager::ErrorCallback(bspCanHandleTypeDef* handle, uint32_t errors) {
    // 检查是否是 Bus-Off 错误
    if ((errors & FDCAN_IT_BUS_OFF) != RESET) {

        // 停止 FDCAN (这会清除硬件的 INIT 状态并关闭中断使能)
        HAL_FDCAN_Stop(handle);

        // 注意：HAL_FDCAN_Stop 会清空所有中断使能寄存器，必须重新开启我们在 ServiceInit 中配置的中断
        HAL_FDCAN_ActivateNotification(handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
        HAL_FDCAN_ActivateNotification(handle, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);
        HAL_FDCAN_ActivateNotification(handle, FDCAN_IT_BUS_OFF, 0);

        // 重启 FDCAN (硬件会开始监听 129 次 11 个隐性位序列以恢复总线)
        HAL_FDCAN_Start(handle);

    }
}

} // namespace bsp

/* ----------------------- 兼容 HAL 库的底层 C 中断回调 ----------------------- */



/**
 * @brief HAL 库 FIFO 0 回调重写
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    bsp::FdcanManager::Instance().DaemonCallback(hfdcan, FDCAN_RX_FIFO0);
}

/**
 * @brief HAL 库 FIFO 1 回调重写
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs) {
    bsp::FdcanManager::Instance().DaemonCallback(hfdcan, FDCAN_RX_FIFO1);
}

/**
 * @brief HAL 库 FDCAN 错误状态回调重写 (用于捕获 Bus-Off)
 */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs) {
    bsp::FdcanManager::Instance().ErrorCallback(hfdcan, ErrorStatusITs);
}

/**
 * @brief 历史遗留 C 接口：直接通过句柄发送数据
 */
uint8_t canx_send_data(bspCanHandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
    bspCanTxHeaderTypeDef header;
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.DataLength = bsp::FdcanInstance::BytesToDLC(len);
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    return (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &header, data) == HAL_OK);
}
