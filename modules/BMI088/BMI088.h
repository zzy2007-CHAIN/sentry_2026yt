/**
 * @file Bmi088.h
 * @brief BMI088 传感器驱动类
 */

#ifndef DEVICE_BMI088_HPP
#define DEVICE_BMI088_HPP

#include "main.h"
#include "PID.h"
#include "bmi088_reg.h"
#include "bsp_power.h"

namespace sensors {

class BMI088 {
public:
    enum InitFlags : uint8_t {
        None            = 0,
        EnableCalib     = 1 << 0,  // 是否在初始化时执行 5000 次零偏校准
        EnableTempCtrl  = 1 << 1   // 是否开启温控
    };

    struct HWConfig {
        SPI_HandleTypeDef* hspi;
        GPIO_TypeDef* acc_port;
        uint16_t acc_pin;
        GPIO_TypeDef* gyro_port;
        uint16_t gyro_pin;
    };

    // 匹配 C 代码中的 MPU_Info_Typedef
    struct RawData {
        int16_t accel_x, accel_y, accel_z;
        int16_t gyro_x, gyro_y, gyro_z;
        int16_t temperature_raw;
    };

    struct ConvertedData {
        float accel[3];     // m/s^2 (或根据灵敏度转换后的值)
        float gyro[3];      // rad/s (或 deg/s)
        float temperature;
    };

    BMI088(const HWConfig& hw, uint8_t flags);

    HAL_StatusTypeDef init(const Control::PID::Config* temp_pid_cfg = nullptr);
    void update(float dt);
    void calibrateGyro(uint16_t samples = 5000);

    const ConvertedData& getData() const { return data_; }

    void HeatControl(); // 温控函数,需要定期调用


protected:


    // 加热电阻标称电压
    float HEATER_NOMINAL_VOLTAGE = 25.2f;
    // 加热电阻预热功率, 单位与PID等同
    float HEATER_PREHEAT_POWER = 1000.0f;
    // 触发预热基础温度
    float HEATER_PREHEAT_BASE_TEMPERATURE = 45.0f;
    // 加热电阻目标温度
    float HEATER_TARGET_TEMPERATURE = 50.0f;
    // 加热电阻预热时间戳
    bool Heater_Preheat_Finished_Flag = false;


private:
    HWConfig hw_;
    uint8_t  flags_;
    RawData  raw_;
    ConvertedData data_;
    Control::PID temp_pid_;

    float gyro_offset_[3] = {0, 0, 0};
    bool  offsets_init_ = false;

    // 灵敏度常量 (根据 BMI088 数据手册, 以 16-bit 输出为基础, 需要根据实际配置的量程进行调整)
    static constexpr float ACCEL_6G_SEN = 0.00179443359375f;
    static constexpr float GYRO_2000_SEN = 0.00106526443603169529841533860381f;
    static constexpr float TEMP_FACTOR = 0.125f;
    static constexpr float TEMP_OFFSET = 23.0f;

    /* 底层 SPI 逻辑 */
    uint8_t readWriteByte(uint8_t tx);
    void accelWriteSingle(uint8_t reg, uint8_t data);
    uint8_t accelReadSingle(uint8_t reg);
    void accelReadMulti(uint8_t reg, uint8_t* buf, uint8_t len);

    void gyroWriteSingle(uint8_t reg, uint8_t data);
    uint8_t gyroReadSingle(uint8_t reg);
    void gyroReadMulti(uint8_t reg, uint8_t* buf, uint8_t len);

    void updateOffsets(); // 对应原版 BMI088_Offset_Update
};

} // namespace sensors

#endif