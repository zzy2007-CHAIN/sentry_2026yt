//
// Created by LENOVO on 2026/12/17.
//

#include "HOMEMADE_IMU.hpp"
#include "bsp_usart.h"
#include <cstring>

namespace Home_made_IMU {
namespace {

constexpr uint8_t kHeader0 = 0x36;
constexpr uint8_t kHeader1 = 0xAF;
constexpr uint8_t kGyro = 0xA2;
constexpr uint8_t kEuler = 0xA3;

USARTInstance* uart = nullptr;
uint8_t pending[16] = {};
uint16_t pending_size = 0;
Home_made_IMU::imu latest = {};
bool gyro_valid = false;
bool yaw_valid = false;

uint8_t Crc8(const uint8_t* data, uint16_t size)
{
    uint8_t crc = 0xFF;
    for (uint16_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = static_cast<uint8_t>((crc >> 1) ^ ((crc & 1) ? 0x8C : 0));
        }
    }
    return crc;
}

uint16_t FrameSize(uint8_t type)
{
    switch (type) {
        case kGyro: return 16;
            case kEuler:
        case 0xA1: return 10;
        case 0xA4: return 12;
        case 0xA5: return 8;
        case 0xA8:
        case 0x95: return 6;
        case 0x93: return 5;
        case 0x97: return 11;
        default:   return 0;
    }
}

int32_t ReadSignedLe(const uint8_t* data, unsigned size)
{
    uint32_t bits = 0;
    for (unsigned i = 0; i < size; ++i) {
        bits |= static_cast<uint32_t>(data[i]) << (8 * i);
    }

    const unsigned width = 8 * size;
    const uint32_t sign = uint32_t{1} << (width - 1);
    return (bits & sign)
        ? static_cast<int32_t>(static_cast<int64_t>(bits) - (int64_t{1} << width))
        : static_cast<int32_t>(bits);
}

void Consume(uint16_t size)
{
    pending_size -= size;
    if (pending_size != 0) {
        std::memmove(pending, pending + size, pending_size);
    }
}

void FeedByte(uint8_t byte)
{
    pending[pending_size++] = byte;

    while (pending_size != 0) {
        if (pending[0] != kHeader0 ||
            (pending_size >= 2 && pending[1] != kHeader1)) {
            Consume(1);
            continue;
        }
        if (pending_size < 3) {
            return;
        }

        const uint8_t type = pending[2];
        const uint16_t size = FrameSize(type);
        if (size == 0) {
            Consume(1);
            continue;
        }
        if (pending_size < size) {
            return;
        }
        if (Crc8(pending, size - 1) != pending[size - 1]) {
            Consume(1);
            continue;
        }

        if (type == 0xA1) {
            for (unsigned i = 0; i < 3; ++i) {
                latest.accel_mps2[i] =
                    ReadSignedLe(pending + 3 + 2 * i, 2) * 0.01f;
            }

            latest.accel_tick_ms = HAL_GetTick();
            latest.accel_valid = true;

        } else if (type == kGyro) {
            for (unsigned i = 0; i < 3; ++i) {
                latest.gyro_dps[i] =
                    ReadSignedLe(pending + 3 + 4 * i, 4) * 0.001f;
            }

            latest.gyro_z_dps = latest.gyro_dps[2];
            latest.gyro_tick_ms = HAL_GetTick();
            gyro_valid = true;
            ++latest.sequence;

        } else if (type == kEuler) {
            for (unsigned i = 0; i < 3; ++i) {
                latest.angle_deg[i] =
                    ReadSignedLe(pending + 3 + 2 * i, 2) * 0.01f;
            }

            latest.yaw_deg = latest.angle_deg[2];
            latest.yaw_tick_ms = HAL_GetTick();
            yaw_valid = true;
            ++latest.sequence;
        }

        Consume(size);
    }
}

void OnReceive()
{
    if (uart == nullptr) {
        return;
    }

    const uint8_t* data = uart->GetRxBuffer();
    const uint16_t size = uart->GetLastRxSize();
    for (uint16_t i = 0; i < size; ++i) {
        FeedByte(data[i]);
    }
}


}  // namespace

    HAL_StatusTypeDef Init()
{
    if (uart == nullptr) {
        uart = USARTInstance::Register({&huart10, 128, OnReceive});
    }

    // 订阅 A2：三轴角速度，100 Hz
    static constexpr uint8_t subscribe_a2[] = {
        0x36, 0xAF, 0x90, 0xA2, 0x64, 0x00, 0x01, 0x98
    };

    // 订阅 A3：欧拉角，100 Hz
    static constexpr uint8_t subscribe_a3[] = {
        0x36, 0xAF, 0x90, 0xA3, 0x64, 0x00, 0x01, 0x17
    };

    // 启动当前 UART 接口的数据输出
    static constexpr uint8_t start_output[] = {
        0x36, 0xAF, 0x91, 0x01, 0x5A
    };

    constexpr uint32_t kTxTimeoutMs = 10U;

    auto status = HAL_UART_Transmit(
        &huart10, subscribe_a2, sizeof(subscribe_a2), kTxTimeoutMs);
    if (status != HAL_OK) {
        return status;
    }

    status = HAL_UART_Transmit(
        &huart10, subscribe_a3, sizeof(subscribe_a3), kTxTimeoutMs);
    if (status != HAL_OK) {
        return status;
    }

    return HAL_UART_Transmit(
        &huart10, start_output, sizeof(start_output), kTxTimeoutMs);
}
bool Read(Home_made_IMU::imu& out, uint32_t max_age_ms)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();

    const uint32_t now = HAL_GetTick();
    const bool fresh = gyro_valid && yaw_valid &&
                       now - latest.gyro_tick_ms <= max_age_ms &&
                       now - latest.yaw_tick_ms <= max_age_ms;
    if (fresh) {
        out = latest;
    }

    __set_PRIMASK(primask);
    return fresh;
}

}  // namespace examen_ahrs
