//
// Created by LENOVO on 2026/9/30.
//

#ifndef BASIC_FRAMEWORKSB_2026_BSP_POWER_H
#define BASIC_FRAMEWORKSB_2026_BSP_POWER_H

/**
 * @file bsp_power.h
 * @brief 板载电源, 包含两个24V和一个5V输出
 *
 */

/* Includes ------------------------------------------------------------------*/

#include "bsp_adc.h"
#include "gpio.h"
#include "stm32h7xx_hal.h"
#include "main.h"

/**
 * @brief Specialized, 板载电源相关, 包括两个24V输出和一个5V输出以及一个电源检测器
 *
 */
class Class_Power
{
public:
    void Init(const bool &__DC24_0_Status = false, const bool &__DC24_1_Status = false, const bool &__DC5_Status = false);

    inline float Get_Power_Voltage() const;

    inline void Set_DC24_0(const bool &__Status);

    inline void Set_DC24_1(const bool &__Status);

    inline void Set_DC5(const bool &__Status);

protected:
    // 初始化相关常量

    // 绑定的ADC
    Struct_ADC_Manage_Object *ADC_Manage_Object;
    // 绑定的ADC缓冲区偏移量
    uint16_t ADC_Buffer_Offset = 0;

    // 常量

    // 内部变量

    // 读变量

    // 写变量

    // 读写变量

    // 内部函数
};

/* Exported variables --------------------------------------------------------*/

extern Class_Power BSP_Power;

/* Exported function declarations --------------------------------------------*/

/**
 * @brief 获取电源电压
 *
 * @return float 电源电压, 单位V
 */
inline float Class_Power::Get_Power_Voltage() const
{
    // 读取ADC值, 偏移量为0
    uint32_t adc_value = ADC_Manage_Object->ADC_Data[ADC_Buffer_Offset];
    // 计算电压, 假设ADC分辨率为16位,
    float voltage = ((float) (adc_value) / (float) (1 << 16)) * 3.3f * 11.0f;
    // 返回电压值
    return (voltage);
}

/**
 * @brief 设置DC24V_0输出
 *
 * @param __DC24_0 true: 输出, false: 不输出
 */
inline void Class_Power::Set_DC24_0(const bool &__Status)
{
    HAL_GPIO_WritePin(POWER_24V_1_GPIO_Port, POWER_24V_1_Pin, __Status ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 设置DC24V_1输出
 *
 * @param __DC24_1 true: 输出, false: 不输出
 */
inline void Class_Power::Set_DC24_1(const bool &__Status)
{
    HAL_GPIO_WritePin(POWER_24V_2_GPIO_Port, POWER_24V_2_Pin, __Status ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/**
 * @brief 设置DC5V输出
 *
 * @param __DC5 true: 输出, false: 不输出
 */
inline void Class_Power::Set_DC5(const bool &__Status)
{
    HAL_GPIO_WritePin(POWER_5V_GPIO_Port, POWER_5V_Pin, __Status ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

#endif //BASIC_FRAMEWORKSB_2026_BSP_POWER_H