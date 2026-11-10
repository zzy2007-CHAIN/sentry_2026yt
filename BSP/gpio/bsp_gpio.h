//
// Created by LENOVO on 2026/10/1.
//
#ifndef BASIC_FRAMEWORKSB_2026_BSP_GPIO_H
#define BASIC_FRAMEWORKSB_2026_BSP_GPIO_H

/**
 * @file bsp_gpio.h
 * @brief 封装 STM32 HAL 库的 GPIO 操作，支持面向对象管理和自动 EXTI 中断派发
 * @version 2.0
 */

#ifdef __cplusplus
extern "C" {
#endif
#include "gpio.h"
#ifdef __cplusplus
}
#endif

#include <array>
#include <functional>

extern bool init_finished;

namespace BSP {

/**
 * @class GPIO
 * @brief GPIO 实例类，通过静态成员实现全局中断管理
 */
class GPIO {
public:
    /**
     * @brief 外部中断触发模式枚举
     */
    enum class EXTIMode {
        None,           ///< 普通输入输出模式
        Rising,         ///< 上升沿触发
        Falling,        ///< 下降沿触发
        RisingFalling   ///< 双边沿触发
    };

    /**
     * @brief EXTI 回调函数类型定义
     * @param instance 触发中断的 GPIO 实例引用
     */
    using Callback_t = std::function<void(GPIO& instance)>;

    /**
     * @brief GPIO 配置结构体
     */
    struct Config {
        GPIO_TypeDef* port;             ///< 端口指针 (如 GPIOA)
        uint16_t pin;                   ///< 引脚号 (如 GPIO_PIN_0)
        GPIO_PinState default_state;    ///< 默认初始状态
        EXTIMode exti_mode;             ///< 中断模式
        Callback_t callback;            ///< 中断回调函数指针/Lambda
        void* user_data;                ///< 用户自定义数据指针 (可选)
    };

public:
    /**
     * @brief 构造函数：初始化 GPIO 实例并自动注册到中断派发器
     * @param config 配置结构体
     */
    explicit GPIO(const Config& config);

    /**
     * @brief 默认构造函数，需要配合GPIO.init()使用
     * @attention 使用默认构造函数创建的实例必须在后续调用 init() 方法进行初始化，否则会导致未定义行为
     */

    GPIO() = default;

    /**
     * @brief 析构函数：从派发器中移除注册记录
     */
    ~GPIO();

    // 禁用拷贝构造和赋值，防止硬件抽象逻辑混乱
    GPIO(const GPIO&) = delete;
    GPIO& operator=(const GPIO&) = delete;


    /**
     * @brief 初始化方法：适用于默认构造的实例
     * @param config 配置结构体
     */
    void init(const Config& config);

    /**
     * @brief 切换引脚电平
     */
    void toggle() const;

    /**
     * @brief 设置引脚为高电平 (Set)
     */
    void set() const;

    /**
     * @brief 设置引脚为低电平 (Reset)
     */
    void reset() const;

    /**
     * @brief 写入指定电平状态
     * @param state 目标状态 (GPIO_PIN_SET / GPIO_PIN_RESET)
     */
    void write(GPIO_PinState state) const;

    /**
     * @brief 读取当前引脚电平
     * @return GPIO_PinState 当前状态
     */
    GPIO_PinState read() const;

    /**
     * @brief 获取当前引脚的引脚号
     * @return uint16_t 引脚掩码 (如 GPIO_PIN_5)
     */
    uint16_t getPin() const { return config_.pin; }

    /**
     * @brief 静态方法：EXTI 中断派发器。由 C 层的 HAL_GPIO_EXTI_Callback 调用
     * @param pin 触发中断的引脚号
     */
    static void dispatchEXTI(uint16_t pin);

private:
    Config config_;

    // 静态管理部分
    static constexpr size_t MAX_GPIO_INSTANCES = 16;                ///< 最大支持的 GPIO 实例数
    static std::array<GPIO*, MAX_GPIO_INSTANCES> instances;         ///< 全局实例指针数组
    static size_t instance_count;                                   ///< 当前已注册的实例数量
};

} // namespace BSP


#endif //BASIC_FRAMEWORKSB_2026_BSP_GPIO_H