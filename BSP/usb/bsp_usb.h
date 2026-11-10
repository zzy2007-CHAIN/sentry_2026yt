//
// Created by LENOVO on 2026/9/30.
//
#ifndef BASIC_FRAMEWORKSB_2026_BSP_USB_H
#define BASIC_FRAMEWORKSB_2026_BSP_USB_H


/**
* @file bsp_usb.h
 * @brief USB CDC 虚拟串口 BSP 层类定义
 * @version 2.0
 */

#include <cstdint>
#include "usbd_cdc_if.h" // 包含由Cube生成的USB CDC接口

/**
 * @brief USB 实例类 (单例)
 */
class USBInstance {
public:
    // 发送缓冲区大小
    static constexpr uint16_t kTxBuffLimit = 2048;
    // 接收缓冲区大小 (由底层 CDC 定义或指定)
    static constexpr uint16_t kRxBuffLimit = 2048;

    /**
     * @brief USB 配置结构体
     */
    struct Config {
        USBCallback tx_callback; // 发送完成回调函数指针，typedef void (*USBCallback)(uint16_t); // USB事件回调函数类型
        USBCallback rx_callback; // 接收完成回调函数指针
    };

public:
    /**
     * @brief 获取单例对象
     */
    static USBInstance& Instance() {
        static USBInstance instance;
        return instance;
    }

    /**
     * @brief 初始化 USB
     * @param config 回调配置
     * @return uint8_t* 指向接收缓冲区的指针
     */
    uint8_t* Init(const Config& config);

    /**
     * @brief 异步发送数据 (带队列)
     * @param buf 数据指针
     * @param len 数据长度
     * @return true 成功入队, false 队列空间不足
     */
    bool Send(uint8_t* buf, uint16_t len);

    /**
     * @brief 供底层中断调用的发送完成通知
     */
    void OnTransmitComplete();

    /**
     * @brief 获取接收到的数据缓冲区
     */
    uint8_t* GetRxBuffer() const { return rx_buffer_ptr_; }

private:
    USBInstance() = default; // 私有构造

    uint8_t* rx_buffer_ptr_ = nullptr;

    /* 发送队列 (FIFO) 逻辑 */
    uint8_t tx_fifo_[kTxBuffLimit]; // 发送环形缓冲区
    uint16_t tx_fifo_head_ = 0;     // 指向队首（下一次写入位置）
    uint16_t tx_fifo_tail_ = 0;     // 指向队尾（下一次读取位置）
    uint16_t tx_fifo_fill_ = 0;     // 当前队列中数据长度

    uint8_t tx_active_buffer_[kTxBuffLimit]; // 连续发送缓存
    bool is_sending_ = false;

    void TryNextTransmit();
};

#endif //BASIC_FRAMEWORKSB_2026_BSP_USB_H