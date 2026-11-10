#pragma once

#include <cstdint>
#include <cmath>

namespace Control {

/**
 * @class PID
 * @brief PID 控制器类，支持梯形积分、变速积分、微分先行、输出滤波等功能
 */
class PID {
public:
    /**
     * @brief PID 优化环节使能标志位（位域控制）
     */
    enum ImproveFlags : uint32_t {
        None               = 0,
        IntegralLimit      = 1 << 0,  ///< 积分限幅
        DerivativeOnMeas   = 1 << 1,  ///< 微分先行 (仅对反馈值求导)
        TrapezoidIntegral  = 1 << 2,  ///< 梯形积分
        OutputFilter       = 1 << 3,  ///< 输出低通滤波
        ChangingIntRate    = 1 << 4,  ///< 变速积分
        DerivativeFilter   = 1 << 5,  ///< 微分低通滤波
        ErrorHandle        = 1 << 6   ///< 错误处理（如堵转检测）
    };

    /**
     * @brief 错误类型枚举
     */
    enum class ErrorType {
        None = 0x00,
        MotorBlocked = 0x01 ///< 电机堵转错误
    };

    /**
     * @brief PID 初始化配置结构体
     */
    struct Config {
        // 基础参数
        float kp = 0;
        float ki = 0;
        float kd = 0;
        float kf = 0;           ///< 前馈增益
        float max_out = 0;          ///< 输出限幅
        float dead_band = 0;        ///< 死区

        // 优化参数
        uint32_t improve_flags = None;
        float integral_limit = 0;   ///< 积分限幅值
        float coef_a = 0;           ///< 变速积分区间 A
        float coef_b = 0;           ///< 变速积分区间 B
        float output_lpf_rc = 0;    ///< 输出滤波截止频率相关 RC 值
        float deriv_lpf_rc = 0;     ///< 微分滤波截止频率相关 RC 值
    };

public:
    /**
     * @brief 构造函数：根据配置初始化 PID 实例
     * @param config PID 配置参数
     */
    explicit PID(const Config& config);

    //默认构造函数，需要后续调用 PID_Init 来设置参数
    PID() = default;

    /**
     * @brief 重新初始化 PID 参数
     * @param config 新的 PID 配置参数
     */
    void Init(const Config& config);

    void Set_Kp(float _kp)
    {
        cfg_.kp = _kp;
    }

    void Set_Ki(float _ki)
    {
        cfg_.ki = _ki;
    }

    void Set_Kd(float _kd)
    {
        cfg_.kd = _kd;
    }

    /**
     * @brief 执行一次标准 PID 计算
     * @return float PID 计算后的输出值
     */
    float calculate();

    /**
     * @brief 执行 MIT 模式 PID 计算 (直接输入测量速度)
     * @param measure_pos 当前位置测量值
     * @param measure_spd 当前速度测量值
     * @param target 目标位置参考值
     * @return float PID 计算后的输出值
     */
    float calculateMIT(float measure_pos, float measure_spd, float target);

    /**
     * @brief 重置 PID 内部状态（清零积分项、误差历史等）
     */
    void reset();

    /**
     * @brief 手动设置积分项的值
     * @param value 目标积分值
     */
    void SetIntegral(float value) { i_out_ = value; }

    /**
     * @brief 手动设置当前值，一般用于外部更新当前测量值
     * @param __Measure 当前测量值
     */
    void Set_Measure(const float &__Measure);

    /**
     * @brief 手动设置目标值，一般用于外部更新当前目标值
     * @param __Target 当前目标值
     */
    void Set_Target(const float &__Target);

    /**
     * @brief 获取当前错误状态
     * @return ErrorType
     */
    ErrorType getError() const { return error_type_; }

    /**
     * @brief 获取当前 PID 输出值
     * @return float 当前输出值
     */
    float Get_Output() const { return output_; }

private:
    // 内部优化计算函数
    void handleTrapezoidIntegral();
    void handleChangingIntegrationRate();
    void handleIntegralLimit();
    void handleDerivativeFilter();
    void handleOutputFilter();
    void handleOutputLimit();
    void handleErrorHandle();
    // 硬件/系统接口适配：获取时间间隔
    float updateDeltaTime();

private:
    Config cfg_;

    // 运行时状态量
    float measure = 0;
    float last_measure_ = 0;
    float target = 0;
    float err_ = 0;
    float last_err_ = 0;
    float last_target_ = 0;

    float p_out_ = 0;
    float i_out_ = 0;
    float d_out_ = 0;
    float f_out_ = 0;
    float iterm_ = 0; ///< 当前步积分增量

    float output_ = 0;
    float last_output_ = 0;
    float last_dout_ = 0;

    float dt_ = 0;
    uint32_t last_dwt_cnt_ = 0;

    ErrorType error_type_ = ErrorType::None;
    uint32_t error_count_ = 0;
};

} // namespace Controla