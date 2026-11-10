//
// Created by LENOVO on 2026/9/30.
//

#include "bsp_adc.h"

__attribute__((section(".AXI_SRAM"))) Struct_ADC_Manage_Object ADC1_Manage_Object = {nullptr};
__attribute__((section(".AXI_SRAM"))) Struct_ADC_Manage_Object ADC2_Manage_Object = {nullptr};
__attribute__((section(".AXI_SRAM"))) Struct_ADC_Manage_Object ADC3_Manage_Object = {nullptr};


/**
 * @brief 初始化ADC
 *
 * @param hadc ADC编号
 * @param Sample_Number 一周期被采样的数据数量, 通道数 * 每个通道的传输数
 */
//参数 Sample_Number：一个周期内要采样的数据数量，通常是“通道数 × 每个通道的转换次数
void ADC_Init(ADC_HandleTypeDef *hadc, uint16_t Sample_Number) {
    HAL_ADCEx_Calibration_Start(hadc, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

    if (hadc->Instance == ADC1) {
        ADC1_Manage_Object.ADC_Handler = hadc;
        HAL_ADC_Start_DMA(hadc, (uint32_t *) &ADC1_Manage_Object.ADC_Data, Sample_Number);
    } else if (hadc->Instance == ADC2) {
        ADC2_Manage_Object.ADC_Handler = hadc;
        HAL_ADC_Start_DMA(hadc, (uint32_t *) &ADC2_Manage_Object.ADC_Data, Sample_Number);
    } else if (hadc->Instance == ADC3) {
        ADC3_Manage_Object.ADC_Handler = hadc;
        HAL_ADC_Start_DMA(hadc, (uint32_t *) &ADC3_Manage_Object.ADC_Data, Sample_Number);
    }

}
