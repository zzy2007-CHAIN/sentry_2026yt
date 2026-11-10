/**
 * @file bsp_usb.cpp
 * @brief USB CDC BSP 层实现，增加了原子性发送队列
 */

#include "bsp_usb.h"
#include <cstring>

uint8_t* USBInstance::Init(const Config& config)
{
    // 调用修改过的 usbd_cdc_if.c 接口，获取接收缓冲并设置回调
    rx_buffer_ptr_ = CDCInitRxbufferNcallback(config.tx_callback, config.rx_callback);
    return rx_buffer_ptr_;
}

/**
 * @brief 发送数据：原子性检查空间并入队
 */
bool USBInstance::Send(uint8_t* buf, uint16_t len)
{
    if (len == 0 || len > kTxBuffLimit) return false;

    // --- 临界区保护 ---
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    // 检查是否有足够空间容纳整包
    if (tx_fifo_fill_ + len > kTxBuffLimit) {
        __set_PRIMASK(primask);
        return false;
    }

    // 入队
    for (uint16_t i = 0; i < len; ++i) {
        tx_fifo_[tx_fifo_head_] = buf[i];
        tx_fifo_head_ = (tx_fifo_head_ + 1) % kTxBuffLimit;
        tx_fifo_fill_++;
    }

    __set_PRIMASK(primask);
    // --- 结束临界区 ---

    if (!is_sending_) {
        TryNextTransmit();
    }

    return true;
}

/**
 * @brief 尝试启动下一次传输
 */
void USBInstance::TryNextTransmit()
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (tx_fifo_fill_ == 0) {
        is_sending_ = false;
        __set_PRIMASK(primask);
        return;
    }

    is_sending_ = true;
    uint16_t send_size = 0;

    // 提取队列数据到连续缓冲区
    while (tx_fifo_fill_ > 0 && send_size < kTxBuffLimit) {
        tx_active_buffer_[send_size++] = tx_fifo_[tx_fifo_tail_];
        tx_fifo_tail_ = (tx_fifo_tail_ + 1) % kTxBuffLimit;
        tx_fifo_fill_--;
    }

    __set_PRIMASK(primask);

    // 调用 USB 底层发送函数 (通常是 CDC_Transmit_FS 或 HS)
    uint8_t result = CDC_Transmit_HS(tx_active_buffer_, send_size);

    if (result != USBD_OK) {
        // 如果底层因为某种原因报错，重置发送状态
        is_sending_ = false;
    }
}

/**
 * @brief 发送完成回调，由底层的 CDC_TransmitCplt 接口调用
 */
void USBInstance::OnTransmitComplete()
{
    TryNextTransmit();
}

/* ---------------- C 风格回调桥接 ---------------- */

// 注意：需要在配置usbconfig时将tx_callback设置为USB_TxCpltCallback
extern "C" void USB_TxCpltCallback(void)
{
    USBInstance::Instance().OnTransmitComplete();
}