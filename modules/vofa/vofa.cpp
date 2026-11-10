#include "vofa.h"
#include <stdio.h>
#include <stdarg.h>

void vofa::Init() {
    // 如果需要初始化，写这里
}

void vofa::Vofatransmit(uint8_t *buffer, uint16_t len) {
    if (buffer == nullptr || len == 0) {
        return;
    }

    CDC_Transmit_HS(buffer, len);
}

void vofa::VofaPrintf(const char *fmt, ...) {
    char buffer[128];

    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(buffer, sizeof(buffer), fmt, args);
    va_end(args);

    if (n <= 0) {
        return;
    }
    uint16_t send_len;

    if (n >= (int)sizeof(buffer)) {
        send_len = (uint16_t)(sizeof(buffer) - 1); // 被截断
    } else {
        send_len = (uint16_t)n;
    }

    CDC_Transmit_HS((uint8_t *)buffer, send_len);
}