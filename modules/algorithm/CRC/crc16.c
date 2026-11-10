#include "crc16.h"

// 用来标记 CRC16 查找表是否已经初始化
// 0：还没生成查找表，init_crc16_tab() 生成表
// 1：已经生成过了
static uint8_t crc_tab16_init = 0;

// CRC16 查找表，共 256 项，由 init_crc16_tab() 生成
static uint16_t crc_tab16[256];

/*
 * 函数：crc_16
 * 作用：计算一段连续数据的 CRC-16 校验值。
 * 参数：
 *   input_str：待校验数据的首地址；如果为 NULL，则直接返回初始 CRC 值。
 *   num_bytes：待校验的数据字节数。
 * 返回：计算得到的 16 位 CRC 值。
 * 说明：
 *   1. 首次调用时会自动调用 init_crc16_tab() 生成查找表。
 *   2. 使用 CRC_START_16 作为初始值。
 *   3. 采用查表法逐字节计算 CRC。
 */
uint16_t crc_16(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t crc;
    const uint8_t *ptr;
    uint16_t a;

    if (!crc_tab16_init)
        init_crc16_tab();

    crc = CRC_START_16;
    ptr = input_str;

    if (ptr != NULL)
    {
        for (a = 0; a < num_bytes; a++)
        {
            crc = (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)*ptr++) & 0x00FF];
        }
    }

    return crc;
}

/*
 * 函数：crc_modbus
 * 作用：计算 Modbus 协议使用的 CRC-16 校验值。
 * 参数：
 *   input_str：待校验数据的首地址；如果为 NULL，则直接返回初始 CRC 值。
 *   num_bytes：待校验的数据字节数。
 * 返回：计算得到的 16 位 CRC 值。
 * 说明：
 *   1. 首次调用时会自动调用 init_crc16_tab() 生成查找表。
 *   2. 使用 CRC_START_MODBUS 作为初始值。
 *   3. Modbus 串口发送时，通常低字节在前、高字节在后。
 */
uint16_t crc_modbus(const uint8_t *input_str, uint16_t num_bytes)
{
    uint16_t crc;
    const uint8_t *ptr;
    uint16_t a;

    if (!crc_tab16_init)
        init_crc16_tab();

    crc = CRC_START_MODBUS;
    ptr = input_str;

    if (ptr != NULL)
    {
        for (a = 0; a < num_bytes; a++)
        {
            crc = (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)*ptr++) & 0x00FF];
        }
    }

    return crc;
}

/*
 * 函数：update_crc_16
 * 作用：根据上一次的 CRC 值和下一个字节，更新 CRC-16 校验值。
 * 参数：
 *   crc：上一次计算得到的 CRC 值。
 *   c：下一个要参与计算的字节。
 * 返回：更新后的 16 位 CRC 值。
 * 说明：
 *   1. 适用于分段、流式计算 CRC。
 *   2. 如果查找表尚未初始化，会自动调用 init_crc16_tab()。
 */
uint16_t update_crc_16(uint16_t crc, uint8_t c)
{
    if (!crc_tab16_init)
        init_crc16_tab();

    return (crc >> 8) ^ crc_tab16[(crc ^ (uint16_t)c) & 0x00FF];
}

/*
 * 函数：init_crc16_tab
 * 作用：初始化 CRC16 查找表。
 * 参数：无。
 * 返回：无。
 * 说明：
 *   1. 根据 CRC_POLY_16 多项式，为 0x00 ~ 0xFF 共 256 个字节生成 CRC 表。
 *   2. 生成后设置 crc_tab16_init = 1，避免重复初始化。
 *   3. 该函数通常不需要用户手动调用，CRC 计算函数会自动调用。
 */
void init_crc16_tab(void)
{
    uint16_t i;
    uint16_t j;
    uint16_t crc;
    uint16_t c;

    for (i = 0; i < 256; i++)
    {
        crc = 0;
        c = i;

        for (j = 0; j < 8; j++)
        {
            if ((crc ^ c) & 0x0001)
                crc = (crc >> 1) ^ CRC_POLY_16;
            else
                crc = crc >> 1;

            c = c >> 1;
        }

        crc_tab16[i] = crc;
    }

    crc_tab16_init = 1;
}