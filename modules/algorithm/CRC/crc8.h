#ifndef BASIC_FRAMEWORKSB_2026_CRC8_H
#define BASIC_FRAMEWORKSB_2026_CRC8_H


#include "main.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define CRC_START_8 0x00

    uint8_t crc_8(const uint8_t *input_str, uint16_t num_bytes);
    uint8_t update_crc_8(uint8_t crc, uint8_t val);

#ifdef __cplusplus
}
#endif


#endif //BASIC_FRAMEWORKSB_2026_CRC8_H