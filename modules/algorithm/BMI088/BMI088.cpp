/**
 * @file Bmi088.cpp
 * @brief BMI088 传感器驱动、零偏校准及带电压采样保护的温控实现
 */

#include "Bmi088.h"
#include "bsp_dwt.h"
#include "bsp_pwm.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include "cmsis_os.h"

#include "basic_math.h"

namespace {
// 温控电压来自 ADC1 第 1 序列（PC4）；DMA 缓冲交替存放 PC4、PA5。
// 只在完成中断中记录采样，电压数值长期不变不代表 ADC 停止工作。
// 缓冲区分成两个等长半区，每半区必须容纳整数对 PC4/PA5，保证半区起点都是 PC4。
static_assert(ADC_BUFFER_SIZE % 4U == 0U, "ADC DMA halves must contain complete PC4/PA5 pairs");
// 中断写、INS 任务读：volatile 保证每次实际访问；成组读取时仍需临界区保护。
volatile uint16_t heater_adc_raw = 0;       ///< 最近一次完成半区中的 PC4 原始值，16 位 ADC 计数
volatile uint32_t heater_adc_tick = 0;      ///< 对应 DMA 完成事件的 HAL 时间戳，单位 ms
volatile bool heater_adc_received = false; ///< 是否收到初始化后的电压采样，防止使用旧缓冲
volatile bool heater_adc_fault = false;    ///< ADC 错误锁存；普通完成回调不能解除

/**
 * @brief 判断温控所依赖的 ADC1 与 DMA 是否处于正常采样状态。
 * @return 句柄正确、ADC 规则组忙、DMA 忙且两者均无错误时返回 true。
 * @note 运行状态不等于采样新鲜度，采样超时由 readHeaterVoltage() 另行检查。
 */
bool IsHeaterAdcRunning()
{
    // ADC_Init() 没有返回值，因此在使用电压前检查实际 ADC/DMA 运行状态。
    // 先检查指针，再调用 HAL 查询，避免 ADC/DMA 尚未启动时访问空句柄。
    if (ADC1_Manage_Object.ADC_Handler != &hadc1 || hadc1.Instance != ADC1 ||
        hadc1.DMA_Handle == nullptr || hadc1.DMA_Handle->Instance == nullptr)
        return false;

    // 内部错误、配置错误、DMA 错误及数据溢出，均不能继续用于加热电压补偿。
    constexpr uint32_t adc_error_states = HAL_ADC_STATE_ERROR_INTERNAL |
        HAL_ADC_STATE_ERROR_CONFIG | HAL_ADC_STATE_ERROR_DMA | HAL_ADC_STATE_REG_OVR;
    const uint32_t state = HAL_ADC_GetState(&hadc1);
    // 循环采样正常运行时保持 BUSY；READY 只表示空闲，不能证明 DMA 正在更新。
    return (state & HAL_ADC_STATE_REG_BUSY) != 0U && (state & adc_error_states) == 0U &&
        HAL_ADC_GetError(&hadc1) == HAL_ADC_ERROR_NONE &&
        HAL_DMA_GetState(hadc1.DMA_Handle) == HAL_DMA_STATE_BUSY &&
        HAL_DMA_GetError(hadc1.DMA_Handle) == HAL_DMA_ERROR_NONE;
}

/**
 * @brief DMA 完成中断中记录一个 PC4 电压样本，不在中断中运行 PID。
 * @param hadc 产生完成事件的 ADC，其他 ADC 的事件不会刷新温控电压。
 * @param index 刚完成半区的起始索引：前半区为 0，后半区为 ADC_BUFFER_SIZE/2。
 */
void RecordHeaterAdcSample(ADC_HandleTypeDef* hadc, uint16_t index)
{
    if (hadc != &hadc1 || heater_adc_fault)
        return;

    // 从刚完成的半区取 PC4 样本，避开 DMA 正在写入的另一半区。
    const volatile uint16_t* samples = ADC1_Manage_Object.ADC_Data;
    heater_adc_raw = samples[index];
    heater_adc_tick = HAL_GetTick();
    heater_adc_received = true;
}
} // namespace

// HAL 的弱回调在此提供实现，仅处理 ADC1 温控电压；ADC 的配置、启动仍由原 BSP 负责。
/** @brief 前半区完成：DMA 已写完索引 0~63，从索引 0 取 PC4。当前总缓冲长度为 128。 */
extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef* hadc)
{
    RecordHeaterAdcSample(hadc, 0U);
}

/** @brief 后半区完成：DMA 已写完索引 64~127，从索引 64 取 PC4，循环回到前半区。 */
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
    RecordHeaterAdcSample(hadc, ADC_BUFFER_SIZE / 2U);
}

/** @brief ADC1 错误中断：锁存故障、作废缓存并立即关闭加热。其他 ADC 不影响此状态。 */
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef* hadc)
{
    if (hadc == &hadc1) {
        heater_adc_fault = true;
        heater_adc_received = false;
        Heat_Power_Control(0); // ADC/DMA 上报错误时立即关闭加热，不等待下一次温控
    }
}

namespace sensors {

bool BMI088::readHeaterVoltage(float& voltage) const
{
    voltage = 0.0f;
    // 与完成/错误中断互斥，避免把旧采样和新时间戳拼在一起。
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const bool valid = heater_adc_received && !heater_adc_fault && IsHeaterAdcRunning();
    const uint16_t raw = heater_adc_raw;
    const uint32_t tick = heater_adc_tick;
    __set_PRIMASK(primask); // 恢复进入前的中断状态，不能直接无条件开中断
    // 无符号时间差兼容 HAL 毫秒计数回绕；超过 100ms 未完成采样即作废。
    if (!valid || HAL_GetTick() - tick > HEATER_VOLTAGE_TIMEOUT_MS)
        return false;

    // 沿用 BSP_Power 的换算：16 位 ADC、3.3V 参考电压、11 倍分压比。
    voltage = static_cast<float>(raw) / 65536.0f * 3.3f * 11.0f;
    // 仅允许 8~36V 参与电压平方补偿，避免零电压除法及异常采样造成过大输出。
    return std::isfinite(voltage) && voltage >= 8.0f && voltage <= 36.0f;
}

HAL_StatusTypeDef BMI088::printAttitude(UART_HandleTypeDef* uart,
                                      float yaw_deg) {
    if (uart == nullptr) {
        return HAL_ERROR;
    }

    char buffer[128];
    const int length = std::snprintf(buffer, sizeof(buffer),
                                    "%.2f\n", static_cast<double>(yaw_deg));
    if (length <= 0 || length >= static_cast<int>(sizeof(buffer))) {
        return HAL_ERROR;
    }

    return HAL_UART_Transmit(uart, reinterpret_cast<uint8_t*>(buffer),
                             static_cast<uint16_t>(length), 2);
}

/**
 * @brief 构造函数
 * @param hw 硬件配置
 * @param flags 初始化标志
 *
 * 设置默认的陀螺仪零偏值（可根据实际校准结果调整）。
 */
BMI088::BMI088(const HWConfig& hw, uint8_t flags) : hw_(hw), flags_(flags) {
    // 默认零偏（出厂经验值，可通过校准更新）
    gyro_offset_[0] = 0.00143171f;
    gyro_offset_[1] = -0.00317063f;
    gyro_offset_[2] = 0.00116327f;
}

/**
 * @brief 初始化传感器
 * @param temp_pid_cfg 温度 PID 配置，若启用温控则必须提供
 * @return HAL_OK 表示成功
 *
 * 初始化流程：
 * 1. 加速度计复位、配置、ID 校验
 * 2. 陀螺仪复位、配置、ID 校验
 * 3. 若启用温控，初始化 PID 并等待温度稳定，最多 120s
 * 4. 若启用校准，连续采集有效静止样本，最多 30s，失败不发布姿态
 */
HAL_StatusTypeDef BMI088::init(const Control::PID::Config* temp_pid_cfg) {
    // 仅在 RTOS INS 任务中初始化；毫秒级等待必须让出 CPU。
    data_valid_ = hardware_ready_ = heater_ready_ = false;
    // 重新初始化时清除上一次温控状态，避免沿用旧的 PID 积分和预热标志。
    temp_pid_.reset();
    Heater_Preheat_Finished_Flag = false;
    last_heat_tick_ = 0;
    Heat_Power_Control(0);
    if (flags_ & EnableTempCtrl) {
        // 这里只清本模块的锁存和缓存，不重新配置或启动 ADC。
        // 清锁后仍必须满足 HAL 状态正常且收到新采样，故硬件故障未恢复时不会开热。
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        heater_adc_fault = false;
        heater_adc_received = false; // 必须等到本次初始化后新的 DMA 完成事件
        __set_PRIMASK(primask);
    }
    if ((flags_ & EnableTempCtrl) && !temp_pid_cfg) return HAL_ERROR;
    uint8_t attempts = 0;
    uint8_t res = 0;
    uint8_t error_status = 0;

    // 1. 加速度计初始化序列 ----------------------------------------------------
    do {
        ++attempts;
        spi_ok_ = true;
        error_status = 0;
        // 读取两次 ID 以确保 SPI 通信正常（第一次可能无效）
        accelReadSingle(BMI088_ACCEL_CHIP_ID);
        DWT_Delay(0.00015f); // 150us
        res = accelReadSingle(BMI088_ACCEL_CHIP_ID);
        DWT_Delay(0.00015f);

        // 软复位加速度计
        accelWriteSingle(BMI088_ACCEL_SOFTRESET, BMI088_ACCEL_SOFTRESET_VALUE);
        osDelay(80); // 80ms 等待复位完成

        // 再次读取 ID 确认复位后通信正常
        accelReadSingle(BMI088_ACCEL_CHIP_ID);
        DWT_Delay(0.00015f);
        res = accelReadSingle(BMI088_ACCEL_CHIP_ID);
        DWT_Delay(0.00015f);

        // 校验加速度计 ID
        if (res != BMI088_ACCEL_CHIP_ID_VALUE) {
            error_status |= 0xff;
            continue;   // 重新尝试整个初始化序列
        }

        // 加速度计配置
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
        // 读取两次 ID
        gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);
        res = gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);

        // 软复位陀螺仪
        gyroWriteSingle(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
        osDelay(80); // 80ms

        // 再次读取 ID
        gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);
        res = gyroReadSingle(BMI088_GYRO_CHIP_ID);
        DWT_Delay(0.00015f);

        // 校验陀螺仪 ID
        if (res != BMI088_GYRO_CHIP_ID_VALUE) {
            error_status |= 0xff;
            continue;
        }

        // 陀螺仪配置
        gyroWriteSingle(BMI088_GYRO_RANGE, BMI088_GYRO_2000);           // ±2000°/s
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_BANDWIDTH, (BMI088_GYRO_2000_230_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set));
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE);     // 正常模式
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_CTRL, BMI088_DRDY_ON);              // 数据就绪中断使能
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_INT3_INT4_IO_CONF, (BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW));
        DWT_Delay(0.00015f);
        gyroWriteSingle(BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3);
        DWT_Delay(0.00015f);

        if (!spi_ok_) error_status = 0xff;
    } while (error_status && attempts < 5); // 最多 5 次，不无限重试
    if (error_status || !spi_ok_) return HAL_ERROR;
    hardware_ready_ = true;

    // 初始化温控，不等待温度达到 50±1℃；运行时 update() 继续调节加热。
    if (flags_ & EnableTempCtrl) {
        temp_pid_.Init(*temp_pid_cfg);
        heater_ready_ = true;
    }
    // 调试期间暂停上电零偏校准：不因 ADC 电压或连续 5000 个静止样本要求阻塞初始化。
    // 暂用构造函数中的默认零偏，可能增加 yaw 漂移；温控中的电压及过温检查仍保留。
    // if (flags_ & EnableCalib) {
    //     const auto status = calibrateGyro(1000);
    //     if (status != HAL_OK) {
    //         heater_ready_ = hardware_ready_ = false;
    //         Heat_Power_Control(0);
    //         return status;
    //     }
    // }
    data_valid_ = false; // 主循环采到新样本后才允许发布姿态。
    return HAL_OK;
}

//陀螺仪零偏校准
HAL_StatusTypeDef BMI088::calibrateGyro(uint16_t samples)
{
    if (!hardware_ready_ || !samples) return HAL_ERROR;
    if ((flags_ & EnableTempCtrl) && !heater_ready_) return HAL_ERROR;
    const uint32_t start = HAL_GetTick();
    uint32_t count = 0;
    double sum[3]{}, sum_square[3]{};
    float first_accel[3]{}, first_gyro[3]{};
    while (HAL_GetTick() - start < 30000U) {
        update(0.001f);
        float gyro[3]{};
        float acc_norm2 = 0.0f, gyro_norm2 = 0.0f;
        bool stationary = data_valid_;
        for (uint8_t axis = 0; axis < 3; ++axis) {
            // update 已扣旧零偏，计算新零偏时加回。
            gyro[axis] = data_.gyro[axis] + gyro_offset_[axis];
            acc_norm2 += data_.accel[axis] * data_.accel[axis];
            gyro_norm2 += gyro[axis] * gyro[axis];
            if (count && (std::fabs(data_.accel[axis] - first_accel[axis]) > 0.20f ||
                          std::fabs(gyro[axis] - first_gyro[axis]) > 0.015f)) stationary = false;
        }
        stationary = stationary && std::fabs(std::sqrt(acc_norm2) - 9.81f) < 0.5f && gyro_norm2 < 0.0064f;
        if (flags_ & EnableTempCtrl) {
            float voltage = 0.0f;
            // 校准仍要求供电采样有效，但不再要求温度达到目标值。
            stationary = readHeaterVoltage(voltage) && stationary;
        }
        if (!stationary) {
            count = 0;
            for (uint8_t axis = 0; axis < 3; ++axis) sum[axis] = sum_square[axis] = 0;
        } else {
            for (uint8_t axis = 0; axis < 3; ++axis) {
                if (!count) { first_accel[axis] = data_.accel[axis]; first_gyro[axis] = gyro[axis]; }
                sum[axis] += gyro[axis]; sum_square[axis] += gyro[axis] * gyro[axis];
            }
            ++count; // 只累计有效、静止且供电正常的连续样本，不等待恒温
            if (count >= samples) {
                bool low_noise = true;
                for (uint8_t axis = 0; axis < 3; ++axis) {
                    const double mean = sum[axis] / count;
                    if (sum_square[axis] / count - mean * mean > 0.000025) low_noise = false;
                }
                if (low_noise) {
                    for (uint8_t axis = 0; axis < 3; ++axis) gyro_offset_[axis] = sum[axis] / count;
                    offsets_init_ = true;
                    return HAL_OK;
                }
                count = 0;
                for (uint8_t axis = 0; axis < 3; ++axis) sum[axis] = sum_square[axis] = 0;
            }
        }
        osDelay(1);
    }
    Heat_Power_Control(0);
    return HAL_TIMEOUT; // 不用不足样本或运动样本覆盖旧零偏
}
/**
 * @brief 温度控制
 *
 * 根据当前温度决定加热策略：
 * - 若温度低于预热基础温度，则使用固定预热输出；
 * - 否则使用 PID 计算加热功率。
 * 最终输出经过电压归一化并限制在 0~10000 范围内。
 * 温度/电压/传感器无效或过温时关闭加热并清除 PID 积分。
 */
void BMI088::HeatControl()
{
    if (flags_ & EnableTempCtrl)
    {
        // 电压检查包含：首个新采样、100ms 时效、故障锁存、ADC/DMA 状态及 8~36V 范围。
        float voltage = 0.0f;
        const bool voltage_valid = readHeaterVoltage(voltage);
        if (!heater_ready_ || !data_valid_ || !std::isfinite(data_.temperature) ||
            data_.temperature >= 60.0f || data_.temperature < -40.0f ||
            !voltage_valid)
        {
            temp_pid_.reset(); // 保护触发后清除旧积分，避免恢复时沿用此前累积输出
            Heater_Preheat_Finished_Flag = false;
            Heat_Power_Control(0); // 电压、温度或采样异常时关闭加热
            return;
        }

        // 判断是否需要预热
        if (data_.temperature < HEATER_PREHEAT_BASE_TEMPERATURE)
        {
            Heater_Preheat_Finished_Flag = false; // 需要预热
        }
        else
        {
            Heater_Preheat_Finished_Flag = true;  // 预热完成
        }

        float tmp;
        if (!Heater_Preheat_Finished_Flag)
        {
            tmp = HEATER_PREHEAT_POWER; // 固定输出 1000；标称电压下占满量程 10000 的 10%
        }
        else
        {
            // PID 调节
            temp_pid_.Set_Target(HEATER_TARGET_TEMPERATURE);
            temp_pid_.Set_Measure(data_.temperature);
            tmp = temp_pid_.calculate();
        }

        // 电阻加热功率与电压平方成正比，乘以 (标称电压/实际电压)^2 保持功率近似一致。
        float output = tmp / (voltage * voltage)
                       * HEATER_NOMINAL_VOLTAGE * HEATER_NOMINAL_VOLTAGE;
        if (!std::isfinite(output)) output = 0.0f;
        Math_Constrain(&output, 0.0f, 10000.0f); // 限制范围
        // 错误中断可能发生在 PID 计算期间，不能让本次旧结果重新打开加热。
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        Heat_Power_Control(heater_adc_fault ? 0U : static_cast<uint16_t>(output));
        __set_PRIMASK(primask);
    }
    else
    {
        Heat_Power_Control(0); // 未启用温控则关闭加热
    }
}

/**
 * @brief 更新传感器数据
 * @param dt 调用周期（当前未使用）
 *
 * 依次读取加速度、温度、陀螺仪数据，检查硬件 ID/SPI/DRDY，每 10ms 执行温控。
 */
void BMI088::update(float dt) {
    data_valid_ = false;
    waiting_for_sample_ = false;
    data_valid_ = false;
    if (!hardware_ready_) { Heat_Power_Control(0); return; }
    spi_ok_ = true;
    uint8_t buf[8]{};
    const bool accel_id_ok = accelReadSingle(BMI088_ACCEL_CHIP_ID) == BMI088_ACCEL_CHIP_ID_VALUE;
    // DRDY 防止把尚未更新的数据计作独立校准样本。
    const bool fresh = (gyroReadSingle(BMI088_GYRO_INT_STAT_1) & 0x80U) != 0;

    // 1. 读取加速度 (6字节)
    accelReadMulti(BMI088_ACCEL_XOUT_L, buf, 6);
    raw_.accel_x = (int16_t)((buf[1] << 8) | buf[0]);
    raw_.accel_y = (int16_t)((buf[3] << 8) | buf[2]);
    raw_.accel_z = (int16_t)((buf[5] << 8) | buf[4]);

    // 转换为 m/s^2（根据 ±6g 量程）
    data_.accel[0] = raw_.accel_x * ACCEL_6G_SEN;
    data_.accel[1] = raw_.accel_y * ACCEL_6G_SEN;
    data_.accel[2] = raw_.accel_z * ACCEL_6G_SEN;

    // 2. 读取温度
    accelReadMulti(BMI088_TEMP_M, buf, 2);
    // 温度数据为 11 位，格式：MSB 在高 8 位，LSB 在高 3 位
    raw_.temperature_raw = (int16_t)((buf[0] << 3) | (buf[1] >> 5));
    if (raw_.temperature_raw > 1023) raw_.temperature_raw -= 2048; // 符号扩展
    data_.temperature = raw_.temperature_raw * TEMP_FACTOR + TEMP_OFFSET;

    // 3. 读取陀螺仪 (从 ID 寄存器开始读 8 字节)
    gyroReadMulti(BMI088_GYRO_CHIP_ID, buf, 8);
    const bool gyro_id_ok = buf[0] == BMI088_GYRO_CHIP_ID_VALUE;
    if (gyro_id_ok) {
        raw_.gyro_x = (int16_t)((buf[3] << 8) | buf[2]);
        raw_.gyro_y = (int16_t)((buf[5] << 8) | buf[4]);
        raw_.gyro_z = (int16_t)((buf[7] << 8) | buf[6]);

        // 转换为 rad/s（根据 ±2000°/s 量程）并减去零偏
        data_.gyro[0] = raw_.gyro_x * GYRO_2000_SEN - gyro_offset_[0];
        data_.gyro[1] = raw_.gyro_y * GYRO_2000_SEN - gyro_offset_[1];
        data_.gyro[2] = raw_.gyro_z * GYRO_2000_SEN - gyro_offset_[2];
    }

    data_valid_ = spi_ok_ && accel_id_ok && gyro_id_ok &&
        std::isfinite(data_.temperature) && data_.temperature >= -40.0f && data_.temperature <= 85.0f;
    for (uint8_t axis = 0; axis < 3; ++axis)
        data_valid_ = data_valid_ && std::isfinite(data_.accel[axis]) && std::isfinite(data_.gyro[axis]);
    // 此时 data_valid_ 只表示读取和物理量正常。
    waiting_for_sample_ = data_valid_ && !fresh;

    const uint32_t now = HAL_GetTick();
    if (!data_valid_ || now - last_heat_tick_ >= 10U)
    {
        HeatControl();
        last_heat_tick_ = now;
    }

    // 放在温控之后：没有新样本时不进入姿态解算或校准。
    data_valid_ = data_valid_ && fresh;
}
//     const uint32_t now = HAL_GetTick();
//     if (!data_valid_ || now - last_heat_tick_ >= 10U) {
//         HeatControl(); // 硬件错误立即关热，正常温控按实际时间每 10ms 调节
//         last_heat_tick_ = now;
//     }
// }
/* --- 底层通信接口实现 --- */

/**
 * @brief SPI 单字节收发
 * @param tx 发送字节
 * @return 接收字节
 */
uint8_t BMI088::readWriteByte(uint8_t tx) {
    uint8_t rx = 0;
    if (!spi_ok_) return rx; // 一次失败后不再连续等待多个字节超时
    if (HAL_SPI_TransmitReceive(hw_.hspi, &tx, &rx, 1, 2) != HAL_OK)
        spi_ok_ = false;
    return rx;
}

/**
 * @brief 加速度计写单个寄存器
 * @param reg 寄存器地址
 * @param data 写入数据
 */
void BMI088::accelWriteSingle(uint8_t reg, uint8_t data) {
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_RESET); // 片选拉低
    readWriteByte(reg);
    readWriteByte(data);
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_SET);   // 片选拉高
}

/**
 * @brief 加速度计读单个寄存器
 * @param reg 寄存器地址
 * @return 读取的数据
 *
 * 注意：加速度计 SPI 读需要发送一个 dummy 字节。
 */
uint8_t BMI088::accelReadSingle(uint8_t reg) {
    uint8_t data;
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);  // 读命令：最高位置 1
    readWriteByte(0x55);        // Dummy 字节
    data = readWriteByte(0x55);
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_SET);
    return data;
}

/**
 * @brief 加速度计读多个寄存器
 * @param reg 起始寄存器地址
 * @param buf 输出缓冲区
 * @param len 读取长度
 */
void BMI088::accelReadMulti(uint8_t reg, uint8_t* buf, uint8_t len) {
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    readWriteByte(0x55); // Dummy
    while (len--) {
        *buf++ = readWriteByte(0x55);
    }
    HAL_GPIO_WritePin(hw_.acc_port, hw_.acc_pin, GPIO_PIN_SET);
}

/**
 * @brief 陀螺仪写单个寄存器
 * @param reg 寄存器地址
 * @param data 写入数据
 */
void BMI088::gyroWriteSingle(uint8_t reg, uint8_t data) {
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_RESET);
    readWriteByte(reg);
    readWriteByte(data);
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_SET);
}

/**
 * @brief 陀螺仪读单个寄存器
 * @param reg 寄存器地址
 * @return 读取的数据
 */
uint8_t BMI088::gyroReadSingle(uint8_t reg) {
    uint8_t data;
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    data = readWriteByte(0x55);
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_SET);
    return data;
}

/**
 * @brief 陀螺仪读多个寄存器
 * @param reg 起始寄存器地址
 * @param buf 输出缓冲区
 * @param len 读取长度
 */
void BMI088::gyroReadMulti(uint8_t reg, uint8_t* buf, uint8_t len) {
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_RESET);
    readWriteByte(reg | 0x80);
    while (len--) {
        *buf++ = readWriteByte(0x55);
    }
    HAL_GPIO_WritePin(hw_.gyro_port, hw_.gyro_pin, GPIO_PIN_SET);
}

} // namespace sensors
