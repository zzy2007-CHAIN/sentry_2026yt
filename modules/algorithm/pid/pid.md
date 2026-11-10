# PID 与 DWT 模块集成使用指南

## 1. 简介
本 PID 模块深度集成了 DWT (Data Watchpoint and Trace) 高精度计时器。相比于传统的定时器固定频率调用，该模块能够根据实际调用间隔 (dt) 动态调整积分和微分的权重，从而在任务调度波动或多任务环境下保持控制器的稳定性。

## 2. 依赖要求
- 硬件：支持 DWT 的 ARM Cortex-M 核心（如 F4, F7, H7 系列）。
- 软件：必须在 main 函数初始化阶段调用 DWT_Init()。

## 3. 核心 API 详解

### 3.1 实例化与配置
使用 Control::PID::Config 结构体进行初始化。建议开启 IntegralLimit（积分限幅）以增强稳健性。

```cpp
Control::PID::Config pid_config {
    .kp = 20.0f,
    .ki = 0.5f,
    .kd = 0.1f,
    .kf = 0.0f,
    .max_out = 5000.0f,
    .improve_flags = Control::PID::IntegralLimit | Control::PID::DerivativeFilter,
    .integral_limit = 1000.0f,
    .deriv_lpf_rc = 0.005f  // 微分滤波截止频率
};

Control::PID my_pid(pid_config);
或者my_pid.Init(pid_config)初始化;
```
### 3.2 异步计算接口
calculate 函数会自动调用 DWT_GetDeltaT。
```cpp
运行
/**
 * @brief 执行 PID 计算
 * @param measure 传感器反馈值 (如当前转速)
 * @param target 设定目标值 (如目标转速)
 * @return float 输出控制量 (如 PWM 占空比或电流值)
 */
 my_pid.Set_Target(target_val); 
 my_pid.Set_Measure(current_val);
float output = my_pid.calculate();
```
## 4. 重点注意事项
### 4.1 首次计算处理
在第一次调用 calculate 之前，或者在系统关闭较长时间后重新开启时，务必调用一次 my_pid.reset ()。
原因：reset () 会内部调用 DWT_GetDeltaT 来更新 last_dwt_cnt_，确保第一次计算时的 dt 是从 reset 时刻开始算起，而不是从程序启动时刻算起，防止积分项爆表。
### 4.2 DWT 溢出限制
DWT 的 CYCCNT 寄存器是 32 位的。在 168MHz 频率下，大约 25 秒会溢出一次。本模块使用的 DWT_GetDeltaT 能够处理单次溢出。
警告：如果两次调用 calculate 的间隔超过了 DWT 溢出周期（约 25 秒），计算得到的 dt 将不准确。
### 4.3 中断安全性
DWT_GetDeltaT 内部使用了 __disable_irq () 保护临界区，因此该 PID 模块可以安全地在不同抢占优先级的任务或中断中使用，但请勿在不同任务中并发操作同一个 PID 实例。
## 5.调试建议
若控制效果抖动严重：
检查 DWT_Init 传入的频率是否与实际 CPU 频率一致。
尝试开启 DerivativeFilter (微分滤波) 并调整 deriv_lpf_rc。
检查反馈信号是否有噪声，导致 DWT 测得的高精度微分项放大噪声。