#include "pid.h"
#include "bsp_dwt.h"
#include <algorithm>

namespace Control {

void PID::reset() {
    measure = last_measure_ = target = last_target_ = err_ = last_err_ = 0;
    p_out_ = i_out_ = d_out_ = f_out_ = iterm_ = output_ = last_output_ = last_dout_ = 0;
    error_count_ = 0;
    error_type_ = ErrorType::None;
    // 初始化阶段不读取 DWT。PID 可能在 RTOS 任务栈上首次构造，
    // 此时只需清零时间基准，第一次 calculate() 再建立计时基准。
    last_dwt_cnt_ = 0;
}


PID::PID(const Config& config) : cfg_(config) {
    reset();
}

void PID::Init(const Config& config)
{
    cfg_ = config;
    reset();
}

float PID::updateDeltaTime() {
    // PID 周期使用 HAL 的毫秒节拍，避免在初始化或调试暂停期间访问 DWT。
    const uint32_t now = HAL_GetTick();
    if (last_dwt_cnt_ == 0U)
    {
        last_dwt_cnt_ = now;
        return 0.001f;
    }

    const uint32_t elapsed_ms = now - last_dwt_cnt_;
    last_dwt_cnt_ = now;
    // 任务周期可能小于 1ms 或调试暂停后很长，均限制到合理范围。
    return std::clamp(static_cast<float>(elapsed_ms) * 0.001f,
                      0.0001f, 0.1f);
}

float PID::calculate() {
    // 1. 从 DWT 模块更新 dt (秒)
    dt_ = updateDeltaTime();

    // measure_ = measure;
    // target_ = target;
    err_ = target - measure;

    if (cfg_.improve_flags & ErrorHandle) handleErrorHandle();

    if (std::abs(err_) > cfg_.dead_band) {
        // 比例项
        p_out_ = cfg_.kp * err_;
        // 积分增量 (基本)
        iterm_ = cfg_.ki * err_ * dt_;
        // 微分项 (基本)
        d_out_ = cfg_.kd * (err_ - last_err_) / dt_;
        // 前馈项
        f_out_ = cfg_.kf * (target - last_target_);

        // --- 应用优化环节 ---
        if (cfg_.improve_flags & TrapezoidIntegral) handleTrapezoidIntegral();
        if (cfg_.improve_flags & ChangingIntRate)  handleChangingIntegrationRate();
        if (cfg_.improve_flags & DerivativeOnMeas) d_out_ = cfg_.kd * (last_measure_ - measure) / dt_;
        if (cfg_.improve_flags & DerivativeFilter) handleDerivativeFilter();
        if (cfg_.improve_flags & IntegralLimit)    handleIntegralLimit();

        i_out_ += iterm_;
        output_ = p_out_ + i_out_ + d_out_ + f_out_;

        if (cfg_.improve_flags & OutputFilter) handleOutputFilter();
        handleOutputLimit();
    } else {
        // 进入死区
        output_ = 0;
        iterm_ = 0;
    }

    last_measure_ = measure;
    last_err_ = err_;
    last_output_ = output_;
    last_dout_ = d_out_;

    return output_;
}

float PID::calculateMIT(float measure_pos, float measure_spd, float target) {
    dt_ = updateDeltaTime();
    measure = measure_pos;
    target = target;
    err_ = target - measure;

    if (cfg_.improve_flags & ErrorHandle) handleErrorHandle();

    if (std::abs(err_) > cfg_.dead_band) {
        p_out_ = cfg_.kp * err_;
        iterm_ = cfg_.ki * err_ * dt_;
        // MIT 模式：d_out 直接由测量速度决定
        d_out_ = cfg_.kd * (-measure_spd);

        if (cfg_.improve_flags & TrapezoidIntegral) handleTrapezoidIntegral();
        if (cfg_.improve_flags & ChangingIntRate)  handleChangingIntegrationRate();
        if (cfg_.improve_flags & DerivativeFilter) handleDerivativeFilter();
        if (cfg_.improve_flags & IntegralLimit)    handleIntegralLimit();

        i_out_ += iterm_;
        output_ = p_out_ + i_out_ + d_out_;

        if (cfg_.improve_flags & OutputFilter) handleOutputFilter();
        handleOutputLimit();
    } else {
        output_ = 0;
        iterm_ = 0;
    }

    last_measure_ = measure;
    last_err_ = err_;
    last_output_ = output_;
    last_dout_ = d_out_;
    return output_;
}

/* --- 私有优化环节实现 --- */
void PID::handleTrapezoidIntegral() {
    iterm_ = cfg_.ki * ((err_ + last_err_) / 2.0f) * dt_;
}

void PID::handleChangingIntegrationRate() {
    if (err_ * i_out_ > 0) {
        float abs_err = std::abs(err_);
        if (abs_err <= cfg_.coef_b) return;
        if (abs_err <= (cfg_.coef_a + cfg_.coef_b)) {
            iterm_ *= (cfg_.coef_a - abs_err + cfg_.coef_b) / cfg_.coef_a;
        } else {
            iterm_ = 0;
        }
    }
}

void PID::handleIntegralLimit() {
    float future_i = i_out_ + iterm_;
    float future_out = p_out_ + future_i + d_out_;

    // 抗饱和 (Anti-Windup)
    if (std::abs(future_out) > cfg_.max_out && (err_ * i_out_ > 0)) {
        iterm_ = 0;
    }

    if (future_i > cfg_.integral_limit) {
        iterm_ = 0;
        i_out_ = cfg_.integral_limit;
    } else if (future_i < -cfg_.integral_limit) {
        iterm_ = 0;
        i_out_ = -cfg_.integral_limit;
    }
}

void PID::handleDerivativeFilter() {
    d_out_ = d_out_ * dt_ / (cfg_.deriv_lpf_rc + dt_) +
             last_dout_ * cfg_.deriv_lpf_rc / (cfg_.deriv_lpf_rc + dt_);
}

void PID::handleOutputFilter() {
    output_ = output_ * dt_ / (cfg_.output_lpf_rc + dt_) +
              last_output_ * cfg_.output_lpf_rc / (cfg_.output_lpf_rc + dt_);
}

void PID::handleOutputLimit() {
    if (output_ > cfg_.max_out) output_ = cfg_.max_out;
    else if (output_ < -cfg_.max_out) output_ = -cfg_.max_out;
}

void PID::handleErrorHandle() {
    if (std::abs(output_) < cfg_.max_out * 0.01f || std::abs(target) < 0.0001f) return;

    if ((std::abs(target - measure) / std::abs(target)) > 0.95f) {
        error_count_++;
    } else {
        error_count_ = 0;
    }

    if (error_count_ > 500) {
        error_type_ = ErrorType::MotorBlocked;
    }
}

void PID::Set_Measure(const float &__Measure)
{
    measure = __Measure;
}

void PID::Set_Target(const float &__Target)
{
    target = __Target;
}


} // namespace Control
