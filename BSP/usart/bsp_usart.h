//
// Created by LENOVO on 2026/9/7.
//

#ifndef BASIC_FRAMEWORKSB_2026_USART_H
#define BASIC_FRAMEWORKSB_2026_USART_H

#include "usart.h" // 包含HAL库生成的usart接口
#include "Config.h"
/**
 * @brief 串口传输模式枚举
 */
enum class UsartTransmitMode {
    None = 0,
    Blocking,
    IT,
    DMA
};

class USARTInstance {
public:
    // 最大接收缓冲区长度
    static constexpr uint16_t kRxBuffLimit = 256;
    // 发送队列大小，根据需求调整
    static constexpr uint16_t kTxBuffLimit = 512;
    // 最大实例数量
    static constexpr uint8_t kMaxInstanceCount = 8;

    // 模块回调函数类型定义
    using ModuleCallback = void (*)();

    /**
     * @brief 串口配置结构体
     */
    struct Config {
        UART_HandleTypeDef* uart_handle; // HAL串口句柄
        uint16_t rx_size;                 // 期望接收的数据长度
        ModuleCallback callback;         // 接收完成后的回调函数
    };

    /**
     * @brief 构造函数
     * @param config 初始化配置
     */
    explicit USARTInstance(const Config& config);

    //  默认构造函数,需要配合Init使用
    USARTInstance() = default;

    /**
     *
     * @param config 初始化配置
     */
    void Init(const Config& config);

    /**
     * @brief 启动串口接收服务
     */
    void ServiceInit();

    /**
     * @brief 发送数据。如果串口忙，数据将被压入队列异步发送
     * @param buf 发送缓冲区指针
     * @param size 发送字节数
     * @param mode 发送模式 (默认DMA)
     * @return bool 返回发送是否成功（进入队列也算成功）
     */
    bool Send(uint8_t* buf, uint16_t size, UsartTransmitMode mode = UsartTransmitMode::DMA);

    /**
     * @brief 获取当前已完成接收的数据缓冲区指针
     * return uint8_t* 已完成接收的数据缓冲区指针
     */
    uint8_t* GetRxBuffer() const { return rx_buffer_finished_; }

    /**
     * @brief 获取当前接收缓冲区的大小
     * @return uint16_t 当前接收缓冲区的大小
     */
    uint16_t GetRxSize() const { return rx_buff_size_; }


    /**
     * @brief 获取上次接收完成的数据长度
     * @return uint16_t 上次接收完成的数据长度
     */
    uint16_t GetLastRxSize() const { return last_rx_size_; }

    /**
     * @brief 获取串口句柄 (用于匹配回调)
     */
    UART_HandleTypeDef* GetHandle() const { return uart_handle_; }

    /* ---------------- 静态管理接口 ---------------- */

    /**
     * @brief 注册实例到全局管理器
     */
    static USARTInstance* Register(const Config& config);

    /**
     * @brief 供全局HAL回调函数调用的分发接口
     */
    static void DispatchRxEvent(UART_HandleTypeDef* huart, uint16_t size);
    static void DispatchTxEvent(UART_HandleTypeDef* huart); // 发送完成分发
    static void DispatchErrorEvent(UART_HandleTypeDef* huart);

private:
    /* 硬件资源 */
    UART_HandleTypeDef* uart_handle_;
    uint16_t rx_buff_size_;
    ModuleCallback module_callback_;

    /* 双缓冲区逻辑 (Ping-Pong Buffer) */
    uint8_t recv_buffer_0_[kRxBuffLimit];
    uint8_t recv_buffer_1_[kRxBuffLimit];
    uint8_t* rx_buffer_active_;   // 正在用于DMA接收的缓冲区
    uint8_t* rx_buffer_finished_; // 接收完成待处理的缓冲区

    /* 发送队列相关 */
    uint8_t tx_fifo_[kTxBuffLimit];  // 发送环形缓冲区
    uint16_t tx_fifo_head_ = 0;      // 指向队首（下一次写入位置）
    uint16_t tx_fifo_tail_ = 0;      // 指向队尾（下一次读取位置）
    uint16_t tx_fifo_fill_ = 0;      // 当前队列中数据长度

    // DMA发送需要一段连续内存，这里增加一个当前的发送暂存区
    uint8_t tx_active_buffer_[kTxBuffLimit];
    bool is_sending_ = false;        // 发送状态机标志位
    UsartTransmitMode last_mode_ = UsartTransmitMode::DMA;

    uint16_t last_rx_size_;

    /* 内部私有方法 */
    void OnReceive(uint16_t size);
    void OnTransmitComplete();       // 发送完成处理
    void OnError();
    void TryNextTransmit();          // 尝试启动下一次传输
};

class bsp_usart {
};


#endif //BASIC_FRAMEWORKSB_2026_USART_H