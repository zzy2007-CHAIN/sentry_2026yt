/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : LPF.c
  * @brief          : ��ͨ�˲���ʵ�֣�һ�� & ���ף�
  * @author         : GrassFan Wang
  * @date           : 2025/12/28
  * @version        : v1.0
  ******************************************************************************
  * @attention      : ���ܴ�����
  ******************************************************************************
  */
/* USER CODE END Header */

/* ����ͷ�ļ� ----------------------------------------------------------------*/
#include "LPF.h"

/**
  * @brief  ���ź�������������ֵ�ķ���
  * @param  input: ���븡����
  * @retval ��������1����������-1���㷵��0
  */
float sign(float input)
{
   return (input > 0.0f) - (input < 0.0f);
}

/**
  * @brief  һ�׵�ͨ�˲�����ʼ��
  * @param  LPF: һ���˲����ṹ��ָ��
  * @param  Alpha: �˲�ϵ�� (0 < Alpha < 1)
  * @retval ��
  */
void LowPassFilter1p_Init(LowPassFilter1p_Info_TypeDef *LPF, float Alpha)
{
  LPF->Alpha = Alpha;
  LPF->Input = 0.0f;
  LPF->Output = 0.0f;
  LPF->Initialized = false;
}

/**
  * @brief  һ�׵�ͨ�˲������¼���
  * @param  LPF: һ���˲����ṹ��ָ��
  * @param  Input: ��ǰ�˲�������ֵ
  * @retval �˲������ֵ
  * @note   �˲���ʽ��������� = ϵ�� �� ��һ����� + (1-ϵ��) �� ��ǰ����
  *         ϵ��ԽС �� ���Խƽ��������λ�ӳ�Խ��
  *         ϵ��Խ�� �� ��Ӧ�ٶ�Խ�죬���˲�Ч��Խ��
  */
float LowPassFilter1p_Update(LowPassFilter1p_Info_TypeDef *LPF, float Input)
{
  LPF->Input = Input;

  // �״����У�������ֵ��ʼ�����
  if(LPF->Initialized == false)
  {
    LPF->Output = LPF->Input;
    LPF->Initialized = true;
  }

  // һ�׵�ͨ�˲������㷨
  LPF->Output = LPF->Alpha * LPF->Output + (1.0f - LPF->Alpha) * LPF->Input;

  return LPF->Output;
}

/**
  * @brief  ���׵�ͨ�˲�����ʼ��
  * @param  LPF: �����˲����ṹ��ָ��
  * @param  Alpha: �˲�ϵ������ [3]
  * @retval ��
  */
void LowPassFilter2p_Init(LowPassFilter2p_Info_TypeDef *LPF, float Alpha[3])
{
  memcpy(LPF->Alpha, Alpha, sizeof(LPF->Alpha));
  LPF->Input = 0.0f;
  memset(LPF->Output, 0, sizeof(LPF->Output));
  LPF->Initialized = false;
}

/**
  * @brief  ���׵�ͨ�˲������¼���
  * @param  LPF: �����˲����ṹ��ָ��
  * @param  Input: ��ǰ�˲�������ֵ
  * @retval �˲������ֵ
  * @note   ���õݹ��˲��㷨
  *         ��� = ϵ��0����һ����� + ϵ��1�����ϴ���� + ϵ��2����ǰ����
  */
float LowPassFilter2p_Update(LowPassFilter2p_Info_TypeDef *LPF, float Input)
{
  LPF->Input = Input;

  // �״����У���ʼ���������ֵ
  if(LPF->Initialized == false)
  {
    LPF->Output[0] = LPF->Input;
    LPF->Output[1] = LPF->Input;
    LPF->Output[2] = LPF->Input;
    LPF->Initialized = true;
  }

  // ��ʷ������λ�������µ����
  LPF->Output[0] = LPF->Output[1];
  LPF->Output[1] = LPF->Output[2];
  LPF->Output[2] = LPF->Alpha[0] * LPF->Output[1] + LPF->Alpha[1] * LPF->Output[0] + LPF->Alpha[2] * LPF->Input;

  return LPF->Output[2];
}
//------------------------------------------------------------------------------