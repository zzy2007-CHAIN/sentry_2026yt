//
// Created by LENOVO on 2026/9/7.
//
/**
 * @file bsp_usart.cpp
 * @brief 串口bsp层实现
 */
#include "bsp_usart.h"
// #include "DR16.h" // DR16 暂停使用。
#include <cstring>

/* 静态全局变量管理 */
static uint8_t g_idx = 0;
// 使用指定段，兼容高性能内存访问
__attribute__((section(".AXI_SRAM"))) static USARTInstance g_usart_instances[USARTInstance::kMaxInstanceCount];

//初始化列表将配置参数赋给成员变量，同时对数组进行零初始化（{}）
USARTInstance::USARTInstance(const Config& config)
    :   uart_handle_(config.uart_handle),
        rx_buff_size_(config.rx_size),
        module_callback_(config.callback),
        recv_buffer_0_{},
        recv_buffer_1_{},
        tx_fifo_{},
        tx_active_buffer_{}
{
    rx_buffer_active_ = recv_buffer_0_;
    rx_buffer_finished_ = recv_buffer_1_;
}

//功能与构造函数类似，用于默认构造后重新初始化
void USARTInstance::Init(const Config& config)
{
    uart_handle_ = config.uart_handle;
    rx_buff_size_ = config.rx_size;
    module_callback_ = config.callback;
    memset(&recv_buffer_0_, 0, sizeof(recv_buffer_0_));
    memset(&recv_buffer_1_, 0, sizeof(recv_buffer_1_));
    memset(tx_fifo_, 0, sizeof(tx_fifo_));
    memset(tx_active_buffer_, 0, sizeof(tx_active_buffer_));
    rx_buffer_active_ = recv_buffer_0_;
    rx_buffer_finished_ = recv_buffer_1_;
}

//关闭 DMA 半传输中断（HT），因为如果启用，当接收数据达到一半时会触发回调
//而我们只需要在空闲中断（数据接收完成）时处理，避免回调被误触发两次
void USARTInstance::ServiceInit()
{
    // 启用DMA接收到空闲中断
    HAL_UARTEx_ReceiveToIdle_DMA(uart_handle_, rx_buffer_active_, rx_buff_size_);
    // 关闭DMA半传输中断(HT)，防止进入两次回调。这是HAL库常见的避坑操作。
    __HAL_DMA_DISABLE_IT(uart_handle_->hdmarx, DMA_IT_HT);
}
//静态工厂方法，用于创建并注册一个串口实例。
//首先检查实例数量是否超限，以及是否重复注册同一个 UART_HandleTypeDef（避免两个实例管理同一个硬件）。
//然后在静态数组中取出下一个可用位置，调用 Init 初始化，再调用 ServiceInit 启动接收。
//返回该实例的指针供上层使用。
USARTInstance* USARTInstance::Register(const Config& config)
{
    if (g_idx >= kMaxInstanceCount) {
        while (1); // 超过最大实例数，死循环或抛出异常
    }
    // 检查是否重复注册
    for (uint8_t i = 0; i < g_idx; ++i) {
        if (g_usart_instances[i].GetHandle() == config.uart_handle) {
            while (1);
        }
    }
    // 实例化并初始化
    USARTInstance* instance = &g_usart_instances[g_idx++];
    instance->Init(config);
    instance->ServiceInit();

    return instance;
}

bool USARTInstance::Send(uint8_t* buf, uint16_t size, UsartTransmitMode mode)
{
    // 基础检查：如果要发送的包本身就超过了缓冲区总长度，永远不可能发成功
    if (size > kTxBuffLimit || size == 0) {
        return false;
    }

    if (mode == UsartTransmitMode::Blocking) {
        HAL_UART_Transmit(uart_handle_, buf, size, 100);
        return true;
    }

    // --- 进入临界区 ---
    // 使用 __disable_irq() 和恢复 PRIMASK 来保证 FIFO 操作的原子性
    // 防止在拷贝过程中被发送完成中断打断，破坏数据一致性
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // 原子性检查：判断当前剩余空间是否足够容纳整个包
    if (tx_fifo_fill_ + size > kTxBuffLimit)
    {
        __set_PRIMASK(primask); // 空间不足，直接退出，不污染缓冲区
        return false;
    }

    // 空间足够，开始拷贝整包数据
    for (uint16_t i = 0; i < size; ++i) {
        tx_fifo_[tx_fifo_head_] = buf[i];
        tx_fifo_head_ = (tx_fifo_head_ + 1) % kTxBuffLimit;
        tx_fifo_fill_++;
    }
    //保存发送模式，供后续实际启动传输时使用。
    last_mode_ = mode;
    // --- 退出临界区 ---
    __set_PRIMASK(primask);
    // 如果当前没在发，手动触发第一次传输
    if (!is_sending_) {
        TryNextTransmit();
    }

    return true;
}

/**
 * @brief 核心逻辑：从队列中提取数据并交给硬件
 */
void USARTInstance::TryNextTransmit()
{
    // 这里也要加临界区保护，因为 tx_fifo_fill_ 和 tail 会在中断里被修改
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (tx_fifo_fill_ == 0) {
        is_sending_ = false;
        __set_PRIMASK(primask);
        return;
    }

    is_sending_ = true;
    uint16_t send_size = 0;

    // 将当前队列中所有数据一次性提取到连续暂存区,因为DMA发送必须是一段连续的内存地址
    // 注意：send_size 不能超过 tx_active_buffer_ 的大小
    while (tx_fifo_fill_ > 0 && send_size < kTxBuffLimit) {
        tx_active_buffer_[send_size++] = tx_fifo_[tx_fifo_tail_];
        tx_fifo_tail_ = (tx_fifo_tail_ + 1) % kTxBuffLimit;
        tx_fifo_fill_--;
    }

    __set_PRIMASK(primask);

    // 启动物理传输
    if (last_mode_ == UsartTransmitMode::DMA)
    {
        HAL_UART_Transmit_DMA(uart_handle_, tx_active_buffer_, send_size);
    }
    else
    {
        HAL_UART_Transmit_IT(uart_handle_, tx_active_buffer_, send_size);
    }
}

/**
 * @brief 发送完成中断回调处理
 */
void USARTInstance::OnTransmitComplete()
{
    // 上一包发完了，检查队列是否还有数据
    TryNextTransmit();
}

void USARTInstance::OnReceive(uint16_t size)
{
    last_rx_size_ = size; // 记录本次实际收到的长度
    // 记录刚收完数据的缓冲区
    rx_buffer_finished_ = rx_buffer_active_;

    // 切换下一个接收缓冲区 (双缓冲机制)，确保下一次接收不会覆盖当前正在处理的数据
    rx_buffer_active_ = (rx_buffer_active_ == recv_buffer_0_) ? recv_buffer_1_ : recv_buffer_0_;

    if (module_callback_ != nullptr) {
        module_callback_();
        // 处理完后清空已完成的buffer，对变长数据解析很重要
        std::memset(rx_buffer_finished_, 0, size);
    }

    // 重新开启DMA接收
    HAL_UARTEx_ReceiveToIdle_DMA(uart_handle_, rx_buffer_active_, rx_buff_size_);
    __HAL_DMA_DISABLE_IT(uart_handle_->hdmarx, DMA_IT_HT);
}

void USARTInstance::OnError()
{
    // 发生错误（如溢出、校验错误）时重置接收
    HAL_UARTEx_ReceiveToIdle_DMA(uart_handle_, recv_buffer_0_, rx_buff_size_);
    __HAL_DMA_DISABLE_IT(uart_handle_->hdmarx, DMA_IT_HT);
}

/* ---------------- 静态分发逻辑 ---------------- */

void USARTInstance::DispatchRxEvent(UART_HandleTypeDef* huart, uint16_t size)
{
    for (uint8_t i = 0; i < g_idx; ++i) {
        if (g_usart_instances[i].GetHandle() == huart) {
            g_usart_instances[i].OnReceive(size);
            return;
        }
    }
}

void USARTInstance::DispatchErrorEvent(UART_HandleTypeDef* huart)
{
    for (uint8_t i = 0; i < g_idx; ++i) {
        if (g_usart_instances[i].GetHandle() == huart) {
            g_usart_instances[i].OnError();
            return;
        }
    }
}

void USARTInstance::DispatchTxEvent(UART_HandleTypeDef* huart)
{
    for (uint8_t i = 0; i < g_idx; ++i) {
        if (g_usart_instances[i].GetHandle() == huart) {
            g_usart_instances[i].OnTransmitComplete();
            return;
        }
    }
}

/* ---------------- C 风格回调接口 ---------------- */

extern "C" {

/**
 * @brief HAL库串口接收事件回调 (DMA/IDLE)
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    // DR16 暂停使用，不再截获 UART 接收回调。
    // if (DR16_OnRxEvent(huart, Size)) {
    //     return;
    // }

    USARTInstance::DispatchRxEvent(huart, Size);
}

/**
 *
 * @brief 发送完成回调 (关键：驱动异步队列的引擎)
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    USARTInstance::DispatchTxEvent(huart);
}

/**
 * @brief HAL库串口错误回调
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    // if (DR16_OnError(huart)) {
    //     return;
    // }
    USARTInstance::DispatchErrorEvent(huart);
}

} // extern "C"
