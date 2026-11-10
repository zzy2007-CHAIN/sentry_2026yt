/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : lowpass_filter.h
  * @brief          : 低通滤波器
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : 待完善
  ******************************************************************************
  */
/* USER CODE END Header */

/* 防止重复包含 -------------------------------------------------------------*/
#ifndef LOWPASS_FILTER_H
#define LOWPASS_FILTER_H

#ifdef __cplusplus
extern "C"
{
#endif

  /* 包含头文件 ----------------------------------------------------------------*/
#include "config.h"

  /* 导出类型定义 --------------------------------------------------------------*/
  /**
   * @brief  一阶低通滤波器信息结构体
   */
  typedef struct
  {
    bool Initialized;       // 初始化标志 0:未初始化 1:已初始化
    float Input;            // 当前输入
    float Output;           // 输出
    float Alpha;            // 滤波系数
  }LowPassFilter1p_Info_TypeDef;

  /**
   * @brief  二阶低通滤波器信息结构体
   */
  typedef struct
  {
    bool Initialized;       // 初始化标志 0:未初始化 1:已初始化
    float Input;            // 当前输入
    float Output[3];        // 输出（当前及过去两次的输出）
    float Alpha[3];         // 滤波系数数组

  }LowPassFilter2p_Info_TypeDef;

  /* 外部函数声明 --------------------------------------------------------------*/

  /**
    * @brief  初始化一阶低通滤波器
    */
void LowPassFilter1p_Init(LowPassFilter1p_Info_TypeDef *LPF,float Alpha);

  /**
    * @brief  更新一阶低通滤波器输出
    */
float LowPassFilter1p_Update(LowPassFilter1p_Info_TypeDef *lpf,float input);

  /**
    * @brief  初始化二阶低通滤波器
    */
void LowPassFilter2p_Init(LowPassFilter2p_Info_TypeDef *lpf,float alpha[3]);

  /**
    * @brief  二阶低通滤波器更新计算
    * @param  LPF: 二阶滤波器结构体指针
    * @param  Input: 当前滤波器输入值
    * @retval 滤波后输出值
    * @note   采用递归滤波算法
    *         输出 = 系数0×上一次输出 + 系数1×上上次输出 + 系数2×当前输入
    */
float LowPassFilter2p_Update(LowPassFilter2p_Info_TypeDef *lpf,float input);

  // 符号函数
float sign(float input);

#ifdef __cplusplus
}
#endif

#endif //LOWPASS_FILTER_H