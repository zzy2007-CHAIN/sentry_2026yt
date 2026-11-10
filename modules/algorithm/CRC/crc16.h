#ifndef __CRC16_H
#define __CRC16_H

#include "main.h"

// crc_16 计算时的 CRC 初始值
#define CRC_START_16      0xFFFF

// crc_modbus 计算时的 CRC 初始值
#define CRC_START_MODBUS  0xFFFF

// CRC16 多项式，0x8005 的反射形式
#define CRC_POLY_16       0xA001

// 计算普通 CRC-16 校验值
uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes);

// 计算 Modbus CRC-16 校验值
uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes);

// 使用上一个 CRC 值和下一个字节，更新 CRC-16 校验值
uint16_t update_crc_16(uint16_t crc, uint8_t c);

// 初始化 CRC16 查找表
void init_crc16_tab(void);

#endif
