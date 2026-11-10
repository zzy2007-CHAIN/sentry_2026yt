/**
 * @file Bmi088.cpp
 * @brief BMI088 传感器驱动实现 (完全对应原版 C 逻辑)
 */

#include "Bmi088.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
#include <cstring>

#include "basic_math.h"

namespace sensors {

BMI088::BMI088(const HWConfig& hw, uint8_t flags) : hw_(hw), flags_(flags) {
    // 默认零偏（若不校准则使用此值，对应 C 代码的 #else 部分）
    gyro_offset_[0] = 0.00143171f;
    gyro_offset_[1] = -0.00317063f;
    gyro_offset_[2] = 0.00116327f;
}

HAL_StatusTypeDef BMI088::init(const Control::PID::Config* temp_pid_cfg) {
    uint8_t res = 0;
    uint8_t error_status = 0;

    // 1. 加速度计初始化序列 ----------------------------------------------------
    do {
        error_status = 0;
        accelReadSingle(BMI088_ACCEL_CHIP_ID); // 第一次读
        DWT_Delay(0.00015f); // 150us
        res = accelReadSingle(BMI088_ACCEL_CHIP_ID); // 第二次读
        DWT_Delay(0.00015f);

        accelWriteSingle(BMI088_ACCEL_SOFTRESET, BMI088_ACCEL_SOFTRESET_VALUE);
        DWT_Delay(0.080f); // 80ms

        accelReadSingle(BMI088_ACCEL_CHIP_ID);
        DWT_Delay(0.00015f);
        res = accelReadSingle(BMI088_ACCEL_CHIP_ID);
        DWT_Delay(0.00015f);

        if (res != BMI088_ACCEL_CHIP_ID_VALUE) {
            error_status |= 0xff;
            continue;
        }

        // 加速度计配置循环
        accelWriteSingle(BMI088_ACCEL_PWR_CTRL, BMI088_ACCEL_ENABLE_ACCEL_ON);
        DWT_Delay(0.00015f);
        accelWriteSingle(BMI088_ACCEL_PWR_CONF, BMI088_ACCEL_PWR_ACTIVE_MODE);
        DWT_Delay(0.00015f);
        accelWriteSingle(BMI088_ACCEL_CONF, (BMI088_ACCEL_NORMAL | BMI088_ACCEL_1600_HZ | BMI088_ACCEL_CONF_MUST_Set));
        DWT_Delay(0.00015f);
        accelWriteSingle(BMI088_ACCEL_RANGE, BMI088_ACCEL_RANGE_6G);
        DWT_Delay(0.00015f);
        accelWriteSingle(BMI088_INT1_IO_CTRL, (BMI088_ACCEL_INT1_IO_ENABLE | BMI088_ACCEL_INT1_GPIO_PP | BMI088_ACCEL_INT1_GPIO_LOW));
        DWT_Delay(0.00015f);
        accelWriteSingle(BMI088_INT_MAP_DATA, BMI088_ACCEL_INT1_DRDY_INTERRUPT);
        DWT_Delay(0.00015f);

        // 2. 陀螺仪初始化序列 --------------------------------------------------
        gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);
        res = gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);

        gyroWriteSingle(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
        DWT_Delay(0.080f);

        gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);
        res = gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);

        if (res != BMI088_GYRO_CHIP_ID_VALUE) {
            error_status |= 0xff;
            continue;
        }

        gyroWriteSingle(BMI088_GYRO_RANGE, BMI088_GYRO_2000);
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_BANDWIDTH, (BMI088_GYRO_2000_230_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set));
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE);
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_CTRL, BMI088_DRDY_ON);
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_INT3_INT4_IO_CONF, (BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW));
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3);
        DWT_Delay(0.00015f);

    } while (error_status);

    // 3. 校准与温控 -----------------------------------------------------------
    if (flags_ & EnableCalib) {
        updateOffsets(); // 对应 BMI088_Offset_Update
    }

    if ((flags_ & EnableTempCtrl) && temp_pid_cfg != nullptr) {
        temp_pid_.Init(*temp_pid_cfg);
    }

    return HAL_OK;
}

void BMI088::updateOffsets() {
    uint8_t buf[8];
    float sum_gyro[3] = {0, 0, 0};

    for (uint16_t i = 0; i < 5000; i++) {
        // 读取加速度数据 (虽然不参与校准计算，但 C 代码里读了)
        accelReadMulti(BMI088_ACCEL_XOUT_L, buf, 6);

        // 读取陀螺仪数据
        gyroReadMulti(BMI088_GYRO_CHIP_ID, buf, 8);
        if (buf[0] == BMI088_GYRO_CHIP_ID_VALUE) {
            int16_t gx = (int16_t)((buf[3] << 8) | buf[2]);
            int16_t gy = (int16_t)((buf[5] << 8) | buf[4]);
            int16_t gz = (int16_t)((buf[7] << 8) | buf[6]);

            sum_gyro[0] += GYRO_2000_SEN * gx;
            sum_gyro[1] += GYRO_2000_SEN * gy;
            sum_gyro[2] += GYRO_2000_SEN * gz;
        }
        DWT_Delay(0.001f);
    }

    gyro_offset_[0] = sum_gyro[0] / 5000.0f;
    gyro_offset_[1] = sum_gyro[1] / 5000.0f;
    gyro_offset_[2] = sum_gyro[2] / 5000.0f;
    offsets_init_ = true;
}

void BMI088::HeatControl()
{
    if (flags_ & EnableTempCtrl)
    {

        // 防止NaN烧板
        if (Basic_Math_Is_Invalid_Float(data_.temperature))
        {
            Heat_Power_Control(0); // 关闭加热
            return;
        }

        // 是否开启预热
        if (data_.temperature < HEATER_PREHEAT_BASE_TEMPERATURE)
        {
            // 需要预热
            Heater_Preheat_Finished_Flag = false;
        }
        else
        {
            // 不需要预热
            Heater_Preheat_Finished_Flag = true;
        }


        float tmp;
        if (!Heater_Preheat_Finished_Flag)
        {
            tmp = HEATER_PREHEAT_POWER;
        }
        else
        {
            temp_pid_.Set_Target(HEATER_TARGET_TEMPERATURE);
            temp_pid_.Set_Measure(data_.temperature);
            tmp = temp_pid_.calculate();
        }
        float output = tmp / (BSP_Power.Get_Power_Voltage() * BSP_Power.Get_Power_Voltage()) * HEATER_NOMINAL_VOLTAGE * HEATER_NOMINAL_VOLTAGE;
        Math_Constrain(&output, 0.0f, 10000.0f);
        Heat_Power_Control(static_cast<uint16_t>(output));


    }
    else
    {
        Heat_Power_Control(0); // 关闭加热
    }
}


void BMI088::update(float dt) {
    uint8_t buf[8];

    // 1. 读取加速度 (6字节)
    accelReadMulti(BMI088_ACCEL_XOUT_L, buf, 6);
    raw_.accel_x = (int16_t)((buf[1] << 8) | buf[0]);
    raw_.accel_y = (int16_t)((buf[3] << 8) | buf[2]);
    raw_.accel_z = (int16_t)((buf[5] << 8) | buf[4]);

    data_.accel[0] = raw_.accel_x * ACCEL_6G_SEN;
    data_.accel[1] = raw_.accel_y * ACCEL_6G_SEN;
    data_.accel[2] = raw_.accel_z * ACCEL_6G_SEN;

    // 2. 读取温度
    accelReadMulti(BMI088_TEMP_M, buf, 2);
    raw_.temperature_raw = (int16_t)((buf[0] << 3) | (buf[1] >> 5));
    if (raw_.temperature_raw > 1023) raw_.temperature_raw -= 2048;
    data_.temperature = raw_.temperature_raw * TEMP_FACTOR + TEMP_OFFSET;

    // 3. 读取陀螺仪 (8字节从 ID 开始)
    gyroReadMulti(BMI088_GYRO_CHIP_ID, buf, 8);
    if (buf[0] == BMI088_GYRO_CHIP_ID_VALUE) {
        raw_.gyro_x = (int16_t)((buf[3] << 8) | buf[2]);
        raw_.gyro_y = (int16_t)((buf[5] << 8) | buf[4]);
        raw_.gyro_z = (int16_t)((buf[7] << 8) | buf[6]);

        data_.gyro[0] = raw_.gyro_x * GYRO_2000_SEN - gyro_offset_[0];
        data_.gyro[1] = raw_.gyro_y * GYRO_2000_SEN - gyro_offset_[1];
        data_.gyro[2] = raw_.gyro_z * GYRO_2000_SEN - gyro_offset_[2];
    }

    // 4. 温控
    static uint32_t heat_control_cnt = 0;
    if (heat_control_cnt % 10 == 0)// 每10次更新进行一次温控（约每10ms一次，具体取决于 update 的调用频率）
        HeatControl();
    heat_control_cnt++;
}

/* --- 底层通信接口实现 --- */

uint8_t BMI088::readWriteByte(uint8_t tx) {
    uint8_t rx;
    HAL_SPI_TransmitReceive(hw_.hspi, &tx, &rx, 1, 10);
    return rx;
}

// 加速度计写：直接写
void BMI088::accelWriteSingle(uint8_t reg, uint8_t data) {
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_RESET);
    readWriteByte(reg);
    readWriteByte(data);
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_SET);
}

// 加速度计读：需要 Dummy Byte
uint8_t BMI088::accelReadSingle(uint8_t reg) {
    uint8_t data;
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    readWriteByte(0x55); // Dummy
    data = readWriteByte(0x55);
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_SET);
    return data;
}

void BMI088::accelReadMulti(uint8_t reg, uint8_t* buf, uint8_t len) {
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    readWriteByte(0x55); // Dummy
    while (len--) {
        *buf++ = readWriteByte(0x55);
    }
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_SET);
}

// 陀螺仪读写：标准 SPI
void BMI088::gyroWriteSingle(uint8_t reg, uint8_t data) {
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_RESET);
    readWriteByte(reg);
    readWriteByte(data);
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_SET);
}

uint8_t BMI088::gyroReadSingle(uint8_t reg) {
    uint8_t data;
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    data = readWriteByte(0x55);
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_SET);
    return data;
}

void BMI088::gyroReadMulti(uint8_t reg, uint8_t* buf, uint8_t len) {
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    while (len--) {
        *buf++ = readWriteByte(0x55);
    }
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_SET);
}

} // namespace sensors
