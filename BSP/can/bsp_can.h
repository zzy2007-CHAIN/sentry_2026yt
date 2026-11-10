//
// Created by LENOVO on 2026/9/5.
//
#ifndef BSP_CAN_HPP
#define BSP_CAN_HPP

#include <cstdint>
#include <cstring>
//提供 std::array 容器，封装固定大小的数组，比原生数组更安全且支持 STL 算法
#include <array>
#include "fdcan.h"
/* ---------------- 类型别名定义，保持与 HAL 库一致 ---------------- */
//比 typedef 更清晰，尤其适合模板别名
//这里将 HAL 库的类型重命名为 bsp 前缀，便于代码模块化和将来替换底层驱动
using bspCanHandleTypeDef = FDCAN_HandleTypeDef;
using bspCanTxHeaderTypeDef = FDCAN_TxHeaderTypeDef;
using bspCanRxHeaderTypeDef = FDCAN_RxHeaderTypeDef;
using bspCanFilterTypeDef = FDCAN_FilterTypeDef;

//命名空间（namespace）用于逻辑分组和避免名称冲突
namespace bsp {

/**
 * @brief FDCAN 工作模式枚举
 */

//enum class 相较于传统 enum 的优势：类型安全、作用域限定、可以指定底层类型（默认是 int）。
//这里未指定底层类型，默认是 int。
//使用强类型枚举可以防止意外将枚举与整数混用。
enum class FdcanMode {
    Classic_mod = 0, // 传统 CAN 模式 (最大 8 字节)
    FD_mod = 1       // CAN FD 模式 (支持波特率切换)
};

//前向声明（forward declaration）告诉编译器 FdcanInstance 是一个类类型，但不给出完整定义。
//这样可以在定义 FdcanConfig 中使用指向 FdcanInstance 的指针，而不必包含其完整定义。
class FdcanInstance; // 前向声明

/**
 * @brief CAN 实例初始化配置结构体
 * 在注册模块时填充此结构体，确定该模块绑定的 CAN 总线和 ID
 */
struct FdcanConfig {
    FdcanMode mode = FdcanMode::Classic_mod;          // CAN 工作模式
    bspCanHandleTypeDef* can_handle;                  // 指向 HAL 库的 FDCAN 句柄 (如 &hfdcan1)
                                                      //can_handle 是裸指针，指向 HAL 库的 FDCAN 句柄
                                                      //在嵌入式环境中，句柄通常是全局变量，所以指针是合适的
    uint32_t tx_id;                                   // 发送报文的 ID
    uint32_t rx_id;                                   // 接收报文的 ID (过滤器将根据此 ID 匹配)
    void (*callback)(FdcanInstance*);                 // 接收中断回调函数，用于解析数据
    void* owner_id = nullptr;                         // 拥有该实例的模块指针（可选）
};

/**
 * @brief FDCAN 实例类
 *        每一个注册到 CAN 服务的模块（如电机、传感器）都会持有一个此类的实例指针
 */
class FdcanInstance {
public:
    FdcanInstance() = default;

    /**
     * @brief 通过当前 CAN 实例发送数据
     * @param timeout_us 超时时间 (us)，建议不要超过任务调度周期
     * @return uint8_t 1: 发送成功; 0: 发送失败或超时
     */
    uint8_t Transmit(uint64_t timeout_us);

    /**
     * @brief 修改发送报文的数据长度 (DLC)
     * @param length 长度 (1-8 字节，经典模式下最大为 8)
     */
    void SetDLC(uint8_t length);

    /**
     * @brief 动态修改发送报文的 ID
     * @param id 目标 ID
     */
    void SetID(uint32_t id);

    // --- 公有成员变量，供回调函数或业务逻辑读取 ---
    FdcanMode mode;                  // 当前模式
    bspCanHandleTypeDef* can_handle; // 绑定的硬件句柄
    bspCanTxHeaderTypeDef tx_conf;   // 发送配置（ID, DLC, FD 格式等）
    uint32_t tx_id;                  // 发送 ID
    uint32_t rx_id;                  // 接收 ID
    uint8_t tx_buff[8];              // 发送缓冲区
    uint8_t rx_buff[8];              // 接收缓冲区
    uint8_t rx_len;                  // 最近一次接收到的数据长度
    void (*can_module_callback)(FdcanInstance*); // 解析函数
    void* id;                        // 指向拥有者的指针 (父对象)

    // 内部转换工具，静态成员函数没有 this 指针，只能访问静态成员
    //两个静态成员函数，用于在字节数和 FDCAN DLC 编码之间转换
    static uint32_t BytesToDLC(uint8_t bytes);
    static uint8_t DLCToBytes(uint32_t dlc);
};

/**
 * @brief FDCAN 管理中心 (单例模式)
 *        负责硬件初始化、实例注册、以及中断产生后的“分发”工作
 */
    //管理所有 CAN 实例的单例类，负责注册、初始化和中断分发
class FdcanManager {
public:
    //constexpr 变量必须由常量表达式初始化，且在编译期求值
    static constexpr uint8_t MAX_CAN_INSTANCES = 24; // 最大支持的实例数量
    static constexpr uint8_t MAX_BUS_NUM = 3;        // 最大支持的物理总线数 (H7 通常为 3)

    /**
     * @brief 获取 FdcanManager 的唯一全局实例
     * @return FdcanManager& 管理器引用
     */
    static FdcanManager& Instance() {
        //GCC 编译器特性，将变量放置到特定的内存段
        //.AXI_SRAM，这是 STM32 微控制器的 AXI SRAM 区域，通常用于需要快速访问的数据。
        //这里强制将单例对象放入特定 RAM 区域，以提高性能或避免默认内存区域不足
        //单例模式（Singleton）：保证类只有一个实例，并提供全局访问点。
        //  静态局部变量：函数内 static 变量在首次调用时初始化，之后保持值；C++11 保证初始化线程安全。
        //__attribute__：非标准 GCC 扩展，用于设置变量属性，例如 section 指定内存段。
        __attribute__((section(".AXI_SRAM"))) static FdcanManager instance;
        return instance;
    }


    // --- 明确禁止拷贝和移动 ---
    //使用 = delete 显式禁用拷贝构造函数、拷贝赋值运算符、移动构造函数和移动赋值运算符
    //防止单例被复制或移动，确保只有一个实例
    FdcanManager(const FdcanManager&) = delete;            // 禁用拷贝构造
    FdcanManager& operator=(const FdcanManager&) = delete; // 禁用赋值运算，operator运算符重载
    FdcanManager(FdcanManager&&) = delete;                 // 禁用移动构造
    FdcanManager& operator=(FdcanManager&&) = delete;      // 禁用移动运算

    /**
     * @brief 注册一个模块到 CAN 服务
     * @param config 初始化配置
     * @return FdcanInstance* 分配给该模块的实例指针
     */
    FdcanInstance* Register(const FdcanConfig& config);

    /**
     * @brief 供 HAL 中断回调调用的处理函数
     * @param handle 产生中断的硬件句柄
     * @param fifo   产生中断的 FIFO (0 或 1)
     */
    void DaemonCallback(bspCanHandleTypeDef* handle, uint32_t fifo);

    /**
     * @brief 供 HAL 错误中断回调调用的处理函数 (主要处理 Bus-Off)
     * @param handle 产生中断的硬件句柄
     * @param errors 错误标志位
     */
    void ErrorCallback(bspCanHandleTypeDef* handle, uint32_t errors);



private:
    // 私有构造，确保全局唯一性
    FdcanManager();

    // 内部硬件初始化逻辑
    HAL_StatusTypeDef ServiceInit(FdcanInstance* instance);
    void AddFilter(FdcanInstance* instance);

    std::array<FdcanInstance, MAX_CAN_INSTANCES> instances_;

    uint8_t current_idx_;                       // 当前已注册的实例数量
    std::array<bool, MAX_BUS_NUM> bus_init_flag_; // 标记物理总线是否已开启
    std::array<bspCanHandleTypeDef*, MAX_BUS_NUM> bus_list_; // 存储指向各总线的 FDCAN 句柄指针
};

} // namespace bsp 命名空间结束


uint8_t canx_send_data(bspCanHandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len);

#endif // BSP_CAN_HPP
