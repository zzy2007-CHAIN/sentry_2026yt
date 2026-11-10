#ifndef BASIC_FRAMEWORKSB_2026_VOFA_H
#define BASIC_FRAMEWORKSB_2026_VOFA_H

#include <stdint.h>
#include "usbd_cdc_if.h"

class vofa {
public:
    void Init();

    // 发送原始数据
    void Vofatransmit(uint8_t *buffer, uint16_t len);

    // 可选：格式化发送文本，类似 printf
    void VofaPrintf(const char *fmt, ...);
};

#endif // BASIC_FRAMEWORKSB_2026_VOFA_H