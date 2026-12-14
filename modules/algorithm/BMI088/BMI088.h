/**
 * @file Bmi088.h
 * @brief BMI088 传感器驱动类
 *
 * 本文件定义了 BMI088 六轴传感器（加速度计 + 陀螺仪）的驱动类。
 * 支持 SPI 通信、零偏校准、温度控制（加热）等功能。
 */

#ifndef DEVICE_BMI088_HPP
#define DEVICE_BMI088_HPP

#include "main.h"
#include "PID.h"
#include "bmi088_reg.h"
#include "bsp_power.h"

namespace sensors {

/**
 * @brief BMI088 传感器驱动类
 */
class BMI088 {
public:
    /**
     * @brief 初始化标志位
     */
    enum InitFlags : uint8_t {
        None            = 0,        ///< 无特殊初始化
        EnableCalib     = 1 << 0,   ///< 是否在初始化时执行陀螺仪零偏校准（5000 次采样）
        EnableTempCtrl  = 1 << 1    ///< 是否开启温度控制（加热）
    };

    /**
     * @brief 硬件配置结构体
     */
    struct HWConfig {
        SPI_HandleTypeDef* hspi;    ///< SPI 句柄
        GPIO_TypeDef* acc_port;     ///< 加速度计片选端口
        uint16_t acc_pin;           ///< 加速度计片选引脚
        GPIO_TypeDef* gyro_port;    ///< 陀螺仪片选端口
        uint16_t gyro_pin;          ///< 陀螺仪片选引脚
    };

    /**
     * @brief 原始数据（未经转换的传感器读数）
     */
    struct RawData {
        int16_t accel_x, accel_y, accel_z;  ///< 加速度计原始值
        int16_t gyro_x, gyro_y, gyro_z;     ///< 陀螺仪原始值
        int16_t temperature_raw;            ///< 温度原始值
    };

    /**
     * @brief 转换后的数据（物理单位）
     */
    struct ConvertedData {
        float accel[3];     ///< 加速度，单位 m/s^2（根据量程转换）
        float gyro[3];      ///< 角速度，单位 rad/s（根据量程转换）
        float temperature;  ///< 温度，单位 ℃
    };

    /**
     * @brief 构造函数
     * @param hw 硬件配置（SPI、片选引脚）
     * @param flags 初始化标志（EnableCalib / EnableTempCtrl）
     */
    BMI088(const HWConfig& hw, uint8_t flags);

    /**
     * @brief 初始化传感器
     * @param temp_pid_cfg 温度控制 PID 配置（若启用温控则必须提供）
     * @return HAL 状态
     *
     * 执行加速度计和陀螺仪的复位、配置、ID 校验，并根据标志位进行零偏校准和温控初始化。
     */
    HAL_StatusTypeDef init(const Control::PID::Config* temp_pid_cfg = nullptr);

    /**
     * @brief 更新传感器数据
     * @param dt 调用周期（秒），当前未使用，保留以兼容接口
     *
     * 读取加速度、温度、陀螺仪数据，进行单位转换，并定期执行温控。
     */
    void update(float dt);

    /**
     * @brief 静止采样校准；仅在 INS 初始化任务中调用，内部用 osDelay 让出 CPU
     * @param samples 采样次数，默认 5000
     *
     * 运动、采样或供电异常时重新采集；不等待目标温度，30s 超时失败且不覆盖原零偏。
     */
    HAL_StatusTypeDef calibrateGyro(uint16_t samples = 5000);
    bool IsDataValid() const { return data_valid_; }
    bool IsWaitingForSample() const { return waiting_for_sample_; }

    /**
     * @brief 获取转换后的数据
     * @return 常量引用，包含加速度、角速度、温度
     */
    const ConvertedData& getData() const { return data_; }

    /**
     * @brief 按 VOFA FireWater 协议发送 yaw 欧拉角（阻塞发送，超时 2ms）
     * @param uart 串口句柄，建议使用 921600 波特率
     * @param yaw_deg 航向角，单位 deg
     * @return 格式化失败返回 HAL_ERROR，否则返回串口发送状态
     * @note 欧拉角由姿态解算模块提供，建议每 100ms 调用一次。
     *       仅发送 yaw（deg），以换行结束。
     */
    static HAL_StatusTypeDef printAttitude(UART_HandleTypeDef* uart,
                                          float yaw_deg);

    /**
     * @brief 温度控制函数，需要定期调用
     *
     * 根据当前温度决定是否预热或使用 PID 调节加热功率。
     */
    void HeatControl();

protected:
    // 加热电阻相关参数（可在派生类中修改）
    float HEATER_NOMINAL_VOLTAGE = 25.2f;               ///< 加热电阻标称电压
    float HEATER_PREHEAT_POWER = 1000.0f;               ///< 预热功率（单位与 PID 输出一致）
    float HEATER_PREHEAT_BASE_TEMPERATURE = 45.0f;      ///< 低于此温度时使用固定功率预热（℃）
    float HEATER_TARGET_TEMPERATURE = 50.0f;            ///< 预热结束后的 PID 目标温度（℃）
    bool Heater_Preheat_Finished_Flag = false;          ///< 预热是否完成标志

private:
    HWConfig hw_;                   ///< 硬件配置
    uint8_t  flags_;                ///< 初始化标志
    RawData  raw_{};                ///< 原始数据
    ConvertedData data_{};          ///< 转换后数据
    Control::PID temp_pid_;         ///< 温度控制 PID 控制器

    float gyro_offset_[3] = {0, 0, 0};  ///< 陀螺仪零偏
    bool  offsets_init_ = false;        ///< 零偏是否已初始化
    bool spi_ok_ = true;                ///< 当前整次 SPI 采样是否成功
    bool waiting_for_sample_ = false;
    bool data_valid_ = false;           ///< 包含硬件 ID、新样本和物理量检查
    bool hardware_ready_ = false;
    bool heater_ready_ = false;         ///< PID 初始化成功且启动流程未失败
    uint32_t last_heat_tick_ = 0;       ///< 上次执行温控的 HAL 时间戳，正常间隔为 10ms

    static constexpr uint32_t HEATER_VOLTAGE_TIMEOUT_MS = 100U; ///< 电压 DMA 采样最长有效时间
    /**
     * @brief 读取仅供温控使用的电源电压快照，保持 BSP 的 ADC 接口不变。
     * @param voltage 输出电压，单位 V；返回 false 时调用者不得使用该值。
     * @return ADC1/DMA 正常、无锁存故障、采样未超过 100ms 且电压为 8~36V 时返回 true。
     * @note 快照来自 BMI088.cpp 内的 ADC1 DMA 完成回调，不以数值变化判断采样是否运行。
     */
    bool readHeaterVoltage(float& voltage) const;

    // 灵敏度常量（根据 BMI088 数据手册，16 位输出）
    static constexpr float ACCEL_6G_SEN = 0.00179443359375f;    ///< 加速度计 ±6g 灵敏度
    static constexpr float GYRO_2000_SEN = 0.00106526443603169529841533860381f; ///< 陀螺仪 ±2000°/s 灵敏度
    static constexpr float TEMP_FACTOR = 0.125f;                ///< 温度转换因子
    static constexpr float TEMP_OFFSET = 23.0f;                 ///< 温度偏移

    /* 底层 SPI 读写函数 */
    uint8_t readWriteByte(uint8_t tx);                          ///< SPI 单字节收发
    void accelWriteSingle(uint8_t reg, uint8_t data);           ///< 加速度计单寄存器写
    uint8_t accelReadSingle(uint8_t reg);                       ///< 加速度计单寄存器读（带 dummy）
    void accelReadMulti(uint8_t reg, uint8_t* buf, uint8_t len);///< 加速度计多寄存器读
    void gyroWriteSingle(uint8_t reg, uint8_t data);            ///< 陀螺仪单寄存器写
    uint8_t gyroReadSingle(uint8_t reg);                        ///< 陀螺仪单寄存器读
    void gyroReadMulti(uint8_t reg, uint8_t* buf, uint8_t len); ///< 陀螺仪多寄存器读


};

} // namespace sensors

#endif
