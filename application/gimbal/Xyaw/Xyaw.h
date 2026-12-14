#pragma once

#include "DM4310.h"
#include <cmath>

/**
 * @namespace Xyaw_4310
 * @brief 小 yaw 轴对外数据类型与限位状态定义
 */
namespace Xyaw_4310 {

/**
 * @struct XyawData
 * @brief 小 yaw 轴实时状态数据
 * @details 由 Xyaw::UpdateMeasure() 周期性刷新；字段均经过有限值校验，
 *          无效帧不会写入，避免 NaN 参与后续控制运算。
 */
struct XyawData {
    float motor_angle = 0.0f;       ///< 编码器原始位置，范围约 [-PI, PI)，未做方向归一
    float relative_angle = 0.0f;    ///< 相对机械零位的连续角度（已按 yaw_direction 归一），用于控制和限幅
    float real_speed = 0.0f;        ///< 按小 yaw 正方向换算后的实际速度，单位 rad/s
    float mos_temperature = 0.0f;   ///< 驱动器 MOS 温度，单位摄氏度
    float rotor_temperature = 0.0f; ///< 电机转子温度，单位摄氏度
};

/**
 * @enum LimitState
 * @brief 软件限位状态
 * @details 由 Xyaw::UpdateLimitState() 根据实际角度与配置边界比较得到，
 *          仅用于状态上报和抑制向外的力矩前馈，不直接切断输出。
 */

enum class LimitState : uint8_t {
    NONE,      ///< 未触发限位（或限位/零位尚未配置）
    MIN_LIMIT, ///< 已达到最小角度限位
    MAX_LIMIT  ///< 已达到最大角度限位
};

} // namespace Xyaw_4310

/**
 * @class Xyaw
 * @brief DM4310 小 yaw 轴控制器
 * @details
 *   本类采用 Meyers 单例（Xyaw::Instance()），内部仅持有一个 DM4310 电机对象，
 *   控制流程为「读取反馈 -> 限位判断 -> 安全检查 -> 生成控制目标 -> 发送」，
 *   由 Xyaw::RunControl() 以固定周期驱动（建议 1 kHz）。
 *
 *   典型使用顺序：
 *     1. Init()              注册电机并配置反馈源；
 *     2. SetCurrentAsZero()  机构位于机械零位时标定软件零位；
 *     3. SetAngleLimits()    配置机械角度边界与内侧安全余量；
 *     4. SetMaxSpeed()       配置目标积分速度上限；
 *     5. SetEnable(true)     允许输出，此后由遥控/自瞄等上层写入目标。
 *
 *   安全策略：上层请求（enable_requested）与保护结果（output_allowed）分离，
 *   在离线、驱动器故障、过温、超出机械边界或零位无效时自动撤销输出。
 */
class Xyaw {
public:
    /**
     * @brief 获取全局唯一实例
     * @details 使用局部静态变量实现线程安全的延迟初始化。
     * @return Xyaw& 单例引用
     */
    static Xyaw& Instance();

    /** @brief 析构函数（单例由静态存储期管理，无需显式释放） */
    ~Xyaw() = default;

    /** @name 单例及生命周期 */
    /** @{ */

    /**
     * @brief 寄存器电机并完成初始化
     * @details 向 DMMotorManager 注册 DM4310（CAN 端口与 ID 见 .cpp 顶部常量），
     *          配置角度/速度反馈源、MIT 参数与力矩模式；
     *          CAN ID 未填写或注册失败时保持未初始化状态。
     * @note 重复调用安全，已初始化时直接返回。
     */
    void Init();

    /**
     * @brief RobotTask 周期入口：更新状态并发送电机控制帧
     * @details 先执行 Update() 完成反馈、保护与目标计算，再调用驱动器的
     *          ControlTick() / Transmit() 执行一次控制与发送。
     * @note 未初始化时直接返回，不访问电机指针。
     */

    void RunControl();

    /**
     * @brief 更新反馈、保护状态与控制目标
     * @details 依次调用 UpdateMeasure()、UpdateLimitState()、SafetyCheck()；
     *          仅当输出许可有效时才调用 YawMotionPlan() 生成本周期控制量。
     */
    void Update();


    /**
     * @brief 设置上层输出许可
     * @param enable true 请求输出；false 立即停止输出并清空目标
     * @details 关闭时同步清空目标、速度与力矩前馈，并发送零力矩、关闭驱动器使能，
     *          保证上层撤销请求后机构不会再有力矩输出。
     */
    void SetEnable(bool enable);

    /** @brief 获取实际输出许可（已包含保护检查结果） */
    bool IsEnabled() const;

    /** @brief 是否已完成初始化（电机注册成功） */
    bool IsInitialized() const;

    /** @brief 电机通信是否在线（由驱动器看门狗判定） */
    bool IsOnline() const;

    bool IsReady() const;

    /** @brief 获取 DM4310 驱动器状态码（反馈帧高 4 位），0 表示无故障 */
    uint8_t GetMotorState() const;

    /** @} */

    /** @name 上层控制接口：遥控、自瞄、大小 yaw 协同均可调用 */
    /** @{ */

    /**
     * @brief 设置相对机械零位的目标角度
     * @param angle 目标角度，单位 rad
     * @details 入参会被限制到带余量的机械范围内；非有限值或轴未就绪时忽略。
     */
    void SetTargetAngle(float angle);

    /**
     * @brief 在当前目标上叠加角度增量
     * @param delta_angle 角度增量，单位 rad
     * @details 若当前无有效目标，先以实际角度重建目标，再叠加增量。
     */
    void AddTargetAngle(float delta_angle);

    /**
     * @brief 按给定角速度把目标积分成位置目标
     * @param speed 目标角速度，单位 rad/s
     * @param dt    本次控制周期，单位 s
     * @details 速度先按 max_speed 限幅，再累加到目标角度；
     *          到达限位且仍向外运动时清零速度目标。
     */
    void SetTargetSpeed(float speed, float dt);

    /** @brief 将目标同步到当前实际角度（首次使能或保护恢复后调用） */
    void ResetTargetToCurrent();

    /** @} */

    /** @name 零位标定 */
    /** @{ */

    /**
     * @brief 将当前位置标定为软件零位
     * @details 记录编码器连续角度作为零点，并清零相对角度、目标与力矩前馈。
     * @return true 标定成功；false 正在输出、电机离线或反馈无效
     * @note 仅在禁止输出且机构处于机械零位时调用；不向驱动器写入永久编码器零点。
     */
    bool SetCurrentAsZero();

    /** @} */

    /** @name 机械限幅配置 */
    /** @{ */

    /**
     * @brief 配置机械角度边界及内侧安全余量
     * @param min_angle 机械最小角度，单位 rad
     * @param max_angle 机械最大角度，单位 rad
     * @param margin    在内侧预留的安全余量，单位 rad，默认 0
     * @return true 配置成功；false 参数非法或当前正在输出
     * @details 要求 min_angle < max_angle、margin >= 0，
     *          且带余量后的有效区间必须包含机械中心 0。
     */
    bool SetAngleLimits(float min_angle,
                        float max_angle,
                        float margin = 0.0f);

    /** @brief 获取有效最小角度（已包含余量），单位 rad */
    float GetMinAngle() const;

    /** @brief 获取有效最大角度（已包含余量），单位 rad */
    float GetMaxAngle() const;

    /** @brief 获取当前限位状态 */
    Xyaw_4310::LimitState GetLimitState() const;

    /** @} */

    /** @name 运动参数和扩展接口 */
    /** @{ */

    /**
     * @brief 设置目标积分速度上限
     * @param speed 最大角速度，单位 rad/s
     * @return true 设置成功；false 非有限值、非正或超过 MIT 协议速度量程
     * @note 该值同时限制角度环输出的期望速度与 SetTargetSpeed() 的积分速度。
     */
    bool SetMaxSpeed(float speed);

    /**
     * @brief 设置机构正方向下的力矩前馈
     * @param torque 力矩前馈，单位 N*m
     * @details 按 MIT 协议力矩量程限幅；实际下发时会乘上方向系数。
     */
    void SetTorqueFeedforward(float torque);

    //获取小 yaw 轴实时状态数据
    const Xyaw_4310::XyawData& GetData() const;
    //获取相对机械零位的连续角度，单位 rad
    float GetRelativeAngle() const;
    //获取实际角速度，单位 rad/s
    float GetRealSpeed() const;
    //获取当前目标角度，单位 rad
    float GetTargetAngle() const;

    float UpdateI6xRemote(float vrb, bool run, float dt);



private:
    /** @brief 私有构造函数，禁止外部实例化 */
    Xyaw() = default;
    /** @brief 禁止拷贝构造，保证单例唯一 */
    Xyaw(const Xyaw&) = delete;
    /** @brief 禁止拷贝赋值，保证单例唯一 */
    Xyaw& operator=(const Xyaw&) = delete;

    /** @name 内部控制流程 */
    /** @{ */

    /**
     * @brief 读取编码器反馈并换算相对角度与速度
     * @details 离线或反馈无效时撤销零位与目标有效性；有效时在临界区内一次性
     *          复制测量值，避免多字段来自不同帧。
     */
    void XYaw_UpdateMeasure();

    /**
     * @brief 生成并写入本周期控制目标
     * @details 先对目标限幅，再写入当前位置参考，并把力矩前馈换算到电机方向；
     *          到达限位时抑制继续向外的力矩前馈。
     */
    void XYawMotionPlan();

    /**
     * @brief 保护检查并决定实际输出许可
     * @details 依次检查上层请求、就绪状态、驱动器故障码、MOS/转子温度，
     *          并在实际角度越过配置边界时撤销请求，避免边界附近反复通断。
     */
    void XYaw_SafetyCheck();

    /**
     * @brief 根据实际角度更新限位状态
     * @details 仅当限位已配置、零位有效且反馈有限时才判断，
     *          使用 LIMIT_EPSILON 容差抑制边界抖动。
     */
    void UpdateLimitState();

    /**
     * @brief 将目标角度限制到有效机械范围内
     * @param angle 待限幅的目标角度，单位 rad
     * @return 限幅后的角度；限位未配置时返回 0
     */
    float LimitTarget(float angle) const;

    /**
     * @brief 获取编码器多圈连续角度
     * @return 连续角度，单位 rad；电机离线时返回 NaN
     * @details 由单圈位置加上圈数乘以协议位置跨度得到。
     */
    float GetMotorTotalAngle() const;

    /**
     * @brief 通用数值限幅
     * @param value 输入值
     * @param min   下限
     * @param max   上限
     * @return 限幅后的值
     */
    static float Constrain(float value, float min, float max);

    /** @} */

private:
    Motor::DM4310Motor* motor = nullptr;  ///< DM4310 电机实例，由 DMMotorManager 持有
    Xyaw_4310::XyawData data{};       ///< 小 yaw 轴实时状态数据

    /** @name 状态 */
    bool initialized = false;        ///< 电机注册完成标志
    bool enable_requested = false;   ///< 上层请求允许输出
    bool output_allowed = false;     ///< 经过保护检查后的实际许可
    bool zero_position_valid = false;///< 软件零位是否有效
    bool limits_configured = false;  ///< 机械限位是否已配置
    bool target_valid = false;       ///< 是否存在有效的位置目标


    /** @name 控制目标 */
    float target_angle = 0.0f;       ///< 相对机械零位的目标角度，单位 rad
    float target_speed = 0.0f;       ///< 目标积分速度，单位 rad/s（不是实际速度）
    float torque_feedforward = 0.0f; ///< 机构正方向下的力矩前馈，单位 N*m


    /** @name 编码器零位与方向 */
    float zero_motor_total_angle = 0.0f; ///< 软件零位对应的编码器连续角度，单位 rad
    float Xyaw_direction = 1.0f;          ///< +1 或 -1，用于统一机构正方向


    /** @name 限幅参数：具体数值按机构配置 */
    float min_angle = XYAW_MIN_ANGLE;          ///< 机械最小角度（未含余量），单位 rad
    float max_angle = XYAW_MAX_ANGLE;           ///< 机械最大角度（未含余量），单位 rad
    float limit_margin = XYAW_LIMIT_MARGIN;        ///< 在物理限位内侧预留的安全余量，单位 rad
    float max_speed = XYAW_DEFAULT_MAX_SPEED;           ///< 目标积分与角度环的速度上限；配置有效值后才允许运动



    Xyaw_4310::LimitState limit_state =
        Xyaw_4310::LimitState::NONE;

    /** 小 yaw 机械限位，单位 rad */
    static constexpr float XYAW_MIN_ANGLE =
        -120.0f * 3.14159265358979323846f / 180.0f;

    static constexpr float XYAW_MAX_ANGLE =
         120.0f * 3.14159265358979323846f / 180.0f;

    /** 限位内侧安全余量，单位 rad */
    static constexpr float XYAW_LIMIT_MARGIN =
        1.0f * 3.14159265358979323846f / 180.0f;

    /** 默认目标最大角速度，单位 rad/s */
    static constexpr float XYAW_DEFAULT_MAX_SPEED = 4.0f;
    /** @name DM4310 MIT 参数 */
    /** @{ */
    float XYaw_MIT_Kp = 5.0f;             ///< MIT 位置增益，范围 [0, 500]0]]
    float XYaw_MIT_Kd = 1.0f;              ///< MIT 速度增益，范围 [0, 5]
    float XYaw_Direction = 1.0f;       ///< 1：编码器正向为逆时针；-1：方向相反
    float XYaw_Mos_Max_Temperature = 90.0f;  ///< MOS 最大允许温度
    float XYaw_Rotor_Max_Temperature = 110.0f;///< 转子最大允许温度
    /** @} */
    // DR16 暂停使用：保留原遥控参数供恢复，当前小 yaw 控制不使用这些参数。
    // static constexpr int32_t Remote_Deadband = 15;
    // static constexpr float Remote_Max_Value = 660.0f;
    // static constexpr float Max_Yaw_Speed = 4.0f; ///< 最大云台空间角速度，单位 rad/s
    // static constexpr float Max_Chassis_Speed = 1500.0f; ///< 最大平移速度，单位 mm/s
    // static constexpr float Max_Chassis_Omega = 4.0f; ///< 分离模式通道 0 的最大自转角速度，单位 rad/s
    // static constexpr float Control_Period = 0.001f; ///< 控制周期，单位 s
    // static constexpr uint32_t Remote_Lost_Timeout = 100U; ///< 失联超时，单位 ms
    /** @name MIT 协议量程，必须与 DM4310 驱动保持一致 */
    /** @{ */
    static constexpr float XYaw_MIT_Position_Min = -12.5f;
    static constexpr float XYaw_MIT_Position_Max = 12.5f;
    static constexpr float XYaw_MIT_Velocity_Min = -30.0f;
    static constexpr float XYaw_MIT_Velocity_Max = 30.0f;
    static constexpr float XYaw_MIT_Torque_Min = -10.0f;
    static constexpr float XYaw_MIT_Torque_Max = 10.0f;

    static constexpr float LIMIT_EPSILON = 0.001f;

    float Xyaw_target_speed_feedforward = 0.0f; ///< 目标角速度前馈，rad/s
    float Xyaw_previous_target_angle = 0.0f;   ///< 上周期角度目标，rad
    bool Xyaw_target_speed_ff_initialized = false;

};
