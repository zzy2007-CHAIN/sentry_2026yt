//
// Created by LENOVO on 2026/9/16.
//

#ifndef BASIC_FRAMEWORKSB_2026_BSP_PWM_H
#define BASIC_FRAMEWORKSB_2026_BSP_PWM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "tim.h"

/**
  * @brief  Starts the PWM signal generation.
  */
void BSP_PWM_Init(void);
/**
  * @brief  Set the BMI088 Heat_Power TIM Capture Compare Register value.
  */
void Heat_Power_Control(uint16_t Compare);
/**
  * @brief  Set the TIM Capture Compare Register value.
  */
void USER_Tim_SetCompare(TIM_HandleTypeDef *htim,uint32_t Channel,uint16_t Compare);


#ifdef __cplusplus
}
#endif

#endif //BASIC_FRAMEWORKSB_2026_BSP_PWM_H