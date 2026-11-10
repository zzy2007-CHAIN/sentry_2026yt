//
// Created by LENOVO on 2026/10/1.
//

#include "bsp_gpio.h"
#include "bsp_gpio.h"

// 全局初始化完成标志位
bool init_finished = false;

namespace BSP {

    // 初始化静态成员变量
    std::array<GPIO*, GPIO::MAX_GPIO_INSTANCES> GPIO::instances = {nullptr};
    size_t GPIO::instance_count = 0;

    /**
     * @brief 构造函数实现
     * @param config 配置项
     */
    GPIO::GPIO(const Config& config) : config_(config) {
        if (instance_count < MAX_GPIO_INSTANCES) {
            instances[instance_count++] = this;
        }
    }

    /**
     * @brief 析构函数实现：安全移除注册
     */
    GPIO::~GPIO() {
        for (size_t i = 0; i < instance_count; ++i) {
            if (instances[i] == this) {
                instances[i] = nullptr;
                // 注意：此处简略处理，生产环境可能需要移动数组元素以保证紧凑性
                break;
            }
        }
    }


    /**
     * @brief 初始化函数实现：注册实例
     * @param config 配置项
     */
void GPIO::init(const Config& config)
    {
        config_ = config;
        if (instance_count < MAX_GPIO_INSTANCES) {
            instances[instance_count++] = this;
        }
    }

    /**
     * @brief 翻转电平
     */
    void GPIO::toggle() const {
        HAL_GPIO_TogglePin(config_.port, config_.pin);
    }

    /**
     * @brief 置高电平
     */
    void GPIO::set() const {
        HAL_GPIO_WritePin(config_.port, config_.pin, GPIO_PIN_SET);
    }

    /**
     * @brief 置低电平
     */
    void GPIO::reset() const {
        HAL_GPIO_WritePin(config_.port, config_.pin, GPIO_PIN_RESET);
    }

    /**
     * @brief 写入状态
     * @param state 状态值
     */
    void GPIO::write(GPIO_PinState state) const {
        HAL_GPIO_WritePin(config_.port, config_.pin, state);
    }

    /**
     * @brief 读取电平
     * @return 引脚电平
     */
    GPIO_PinState GPIO::read() const {
        return HAL_GPIO_ReadPin(config_.port, config_.pin);
    }

    /**
     * @brief 静态中断派发函数
     * @param pin 中断源引脚
     */
    void GPIO::dispatchEXTI(uint16_t pin) {
        for (size_t i = 0; i < instance_count; ++i) {
            if (instances[i] != nullptr && instances[i]->config_.pin == pin) {
                if (instances[i]->config_.callback) {
                    instances[i]->config_.callback(*instances[i]);
                }
                // 找到对应的引脚即退出，因为一个 Pin 只对应一个 EXTI 线
                return;
            }
        }
    }

} // namespace BSP

/**
 * @brief 覆盖 HAL 库的 C 弱函数。当中断发生时，路由至 C++ 类静态处理函数
 * @param GPIO_Pin 中断引脚
 */

#ifdef __cplusplus
extern "C"
{
#endif

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (!init_finished)
    {
        return;
    }
    BSP::GPIO::dispatchEXTI(GPIO_Pin);
}

#ifdef __cplusplus
}
#endif