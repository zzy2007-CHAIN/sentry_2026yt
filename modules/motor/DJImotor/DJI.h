/**
 * @file dji_motor.h
 * @brief DJI 智能电机 C++ 封装库
 * @details 包含 M3508、M2006、GM6020 电机的控制逻辑、数据解析及多电机发送管理器。
 *          利用单例模式管理多电机通讯，支持级联 PID 控制及离线保护机制。
 * @author Refactored Developer
 * @date 2024-03-22
 * @version 2.0
 */

#pragma once

#include "motor_def.h"
#include "PID.h"
#include "bsp_can.h"
#include "Daemon.h"
#include <vector>
#include <array>

class MotorPowerLimiter;

/**
 * @namespace Motor
 * @brief 电机控制相关的命名空间
 */
namespace Motor {

/**
 * @struct DJIMeasure
 * @brief 大疆电机反馈测量数据结构体
 * @details 存储从 CAN 总线解析出的原始数据以及计算后的物理量（角度、速度、电流等）
 */
struct DJIMeasure {
    uint16_t last_ecd = 0;        ///< 上一次循环的编码器原始值 (0 ~ 8191)
    uint16_t ecd = 0;             ///< 当前循环的编码器原始值 (0 ~ 8191)
    float angle_single_round = 0; ///< 映射到单圈内的角度 (0 ~ 2pi)
    float speed_rads = 0;          ///< 电机当前角速度 (单位: 弧度/秒)
    int16_t current_raw = 0;      ///< 电调反馈的原始电流/转矩数值
    uint8_t temperature = 0;      ///< 电机内部温度 (单位: 摄氏度)

    float real_current = 0;       ///< 转换后的实际电流值 (单位: A)
    float shaft_speed_rads = 0;  ///< 轴端实际角速度 (单位: 弧度/秒)，考虑了减速比
    float total_angle = 0;        ///< 累计总角度 (考虑多圈，连续变化)
    int32_t total_round = 0;      ///< 累计旋转圈数 (顺时针为正)
};

/**
 * @class DJIMotor
 * @brief 单个大疆电机实例类
 * @details 封装了单电机的状态机、PID 控制器、数据反馈解析及安全监控
 */
class DJIMotor {
public:
    /**
     * @brief 构造函数
     * @param config 电机初始化配置结构体，包含 PID、CAN、电机类型等所有参数
     */
    DJIMotor(const MotorInitConfig& config);

    /**
     * @brief 执行一次控制律计算
     * @details 根据当前闭环模式（位置、速度、电流）依次计算级联 PID，并更新待发送电流值
     */
    void ControlTick();

    /**
     * @brief 解析接收到的 FDCAN 报文
     * @param instance 指向触发回调的 FDCAN 实例。函数会解析其接收缓冲区
     * @note 此函数通常作为 FDCAN 注册时的回调函数使用
     */
    void Decode(bsp::FdcanInstance* instance);

    /**
     * @brief 设置电机控制的目标参考值
     * @param ref 参考值。根据 outer_loop_type 的不同，单位可能是弧度或弧度/秒
     */
    void SetRef(float ref) { controller_.pid_ref = ref; }

    /**
     * @brief 设置电机的使能状态
     * @param en true 为使能，false 为紧急停止（输出清零）
     */
    void SetEnable(bool en) { working_state_ = en ? WorkingState::ENABLED : WorkingState::STOP; }

    /**
     * @brief 设置电机的功率模型系数
     * @param k0-k5 功率模型的六个系数，具体模型形式请参考 power_calculate() 函数实现
     * @note 默认系数适用于 M3508 电机，如果要控制其他型号电机的功率或者对每个电机都单独 进行建模，需要根据实际测试数据调整这些系数
     */
    void SetPowerModelFactor(float k0, float k1, float k2, float k3, float k4, float k5)
    {
        Power_K_0 = k0;
        Power_K_1 = k1;
        Power_K_2 = k2;
        Power_K_3 = k3;
        Power_K_4 = k4;
        Power_K_5 = k5;
    }

    /**
     *
     * @param feedforward_ 角度前馈值，单位与位置环设定值相同
     */
    void SetAngleFeedforward(float feedforward_) { angle_feedforward = feedforward_; }

    /**
     *
     * @param feedforward_ 速度前馈值，单位与速度环设定值相同
     */
    void SetSpeedFeedforward(float feedforward_) { speed_feedforward = feedforward_; }

    /**
     *
     * @param feedforward_ 电流前馈值，单位与电流环设定值相同
     */
    void SetCurrentFeedforward(float feedforward_) { current_feedforward = feedforward_;}

    /** @name Getter 接口
     * @{ */

    /**
     * @brief 获取当前的测量数据
     * @return DJIMeasure 当前的测量数据结构体，包含角度、速度、电流等信息
     */
    const DJIMeasure& GetMeasure() const { return measure_; }

    /** @brief 获取当前的运行状态
     * @return WorkingState 当前的运行状态枚举值，表示电机是停止、还是使能状态
     */
    WorkingState GetWorkingState() const { return working_state_; }

    /** @brief 获取当前的电流设定值
     * @return float 当前准备发送的电流值，单位为安培
     */
    float GetOutputCurrent() const { return set_current_; }

    /** @brief 获取当前绑定的 CAN 发送参数
     * @return sender_group_ 该电机绑定的 CAN 发送报文组索引 (0-11)
     */
    uint8_t GetSenderGroup() const { return sender_group_; }

    /** @brief 获取当前绑定的 CAN 发送参数
     * @return message_idx_ 该电机在发送报文中的字节偏移位置 (0-3)
     */
    uint8_t GetMessageIdx() const { return message_idx_; }

    /** @brief 获取当前的在线状态
     * @return OnlineState 当前的在线状态枚举值，表示电机是在线还是离线
     */
    OnlineState GetOnlineStatus() const { return online_status_; }

    /** @brief 获取当前的功率估计值
     * @details 该值是根据当前的电流设定值和测量的速度，利用预设的功率模型系数计算出的下一时刻的功率估计值
     */
    float GetPowerEstimate() const { return Power_Estimate; }

    void SetAngleLoopEnabled(bool enable)
    {
        const auto angle_bit = static_cast<uint8_t>(LoopType::ANGLE_LOOP);
        const bool was_enabled = (setting_.close_loop_type_mask & angle_bit) != 0U;

        if (was_enabled == enable) {
            return;
        }

        if (enable) {
            setting_.close_loop_type_mask |= angle_bit;
            setting_.outer_loop_type = LoopType::ANGLE_LOOP;
        } else {
            setting_.close_loop_type_mask &= static_cast<uint8_t>(~angle_bit);
            setting_.outer_loop_type = LoopType::SPEED_LOOP;
        }

        controller_.angle_PID.reset();
        controller_.speed_PID.reset();
    }

protected:

    /**
 * @brief 计算当前的功率估计值
 * @details 根据当前的电流设定值和测量的速度，利用预设的功率模型系数计算出下一时刻的功率估计值
 * @note 功率模型的具体形式为: Power_Estimate = K0 + K1*I + K2*w + K3*I*w + K4*I^2 + K5*w^2，其中 I 是电流，w 是角速度
 */
    void PowerEstimateCaculate()
    {
        Power_Estimate = Power_K_0 + Power_K_1 * set_current_ + Power_K_2 * measure_.speed_rads
                         + Power_K_3 * measure_.speed_rads * set_current_ + Power_K_4 * set_current_ * set_current_
                         + Power_K_5 * measure_.speed_rads * measure_.speed_rads;
    }

private:
    /**
     * @brief Static CAN RX trampoline for DJIMotor instance dispatch
     * @details
     * `bsp_can` expects a plain function pointer callback. This static function
     * converts `FdcanInstance::id` back to `DJIMotor*` and forwards to
     * `Decode(instance)`, so each matched motor feedback frame is parsed by
     * its owning object.
     * @param instance FDCAN instance carrying the received frame and owner id
     */
    static void CanRxCallback(bsp::FdcanInstance* instance);

    /**
     * @brief 离线回调处理
     * @details 当 Daemon 模块检测到通讯超时时自动调用，将电机设为停止状态
     */
    void OnLost();

    /**
     * @brief 更新多圈累加角度
     * @details 处理编码器 0-8191 跨越点，维护 total_round 和 total_angle
     */
    void UpdateMultiTurn();


    // 功率计算系数(默认是3508的功率模型系数,如果要控制其他电机的功率,需要修改这些系数)
    float Power_K_0 = 0.6641993430428782f;
    float Power_K_1 = 0.006444295981325497f;
    float Power_K_2 = 0.0001423857166749977f;
    float Power_K_3 = 0.01764443017662443f;
    float Power_K_4 = 0.16501438467529175f;
    float Power_K_5 = 3.0967217636825096e-05f;

    // 一圈编码器刻度
    uint16_t Encoder_Num_Per_Round = 8192;
    // 电流到输出的转化系数
    float Current_To_Out = 0.0f;
    //电流转换系数 (用于将原始反馈转为安培)
    float ECD_To_Current = 0;
    // 理论最大输出电流
    float Theoretical_Output_Current_Max = 3.0f;
    // 下一时刻的功率估计值, W
    float Power_Estimate;
    //电机减速比
    float Gear_Ratio = 1.0f;


    MotorType type_;                 ///< 电机型号 (M3508/M2006/GM6020)
    ControlSetting setting_;         ///< 控制模式配置 (闭环类型、方向等)
    Controller controller_;          ///< PID 控制器及前馈参数
    DJIMeasure measure_;             ///< 实时测量数据

    float target_angle_ = 0;              ///< 位置环目标角度 (单位: 弧度)
    float target_speed_ = 0;              ///< 速度环目标角速度 (单位: 弧度/秒)
    float target_current_ = 0;           ///< 电流环目标电流 (单位: A)

    float angle_feedforward = 0;           ///< 角度环前馈值
    float speed_feedforward = 0;           ///< 速度环前馈值
    float current_feedforward = 0;         ///< 电流环前馈值

    WorkingState working_state_ = WorkingState::STOP; ///< 当前运行状态
    OnlineState online_status_ = OnlineState::OFFLINE; ///< 在线状态 (在线/离线)
    PowerLimitStatus power_limit_status_;             ///< 功率限制开启状态

    float set_current_ = 0;          ///< 经过 PID 计算后准备发送的电流值 (控制量)
    float set_ecd_ = 0;             ///< 经过 PID 计算后准备发送的编码器值
    bool is_first_frame_ = true;     ///< 是否为上电后的第一帧数据 (用于初始化圈数)

    uint8_t sender_group_ = 0;       ///< 该电机绑定的 CAN 发送报文组索引 (0-11)
    uint8_t message_idx_ = 0;        ///< 该电机在发送报文中的字节偏移位置 (0-3)

    bsp::FdcanInstance* can_ins_ = nullptr; ///< 指向绑定的 FDCAN 硬件实例
    DaemonInstance daemon_;                         ///< 离线监测看门狗

    friend class DJIMotorManager;    ///< 允许管理器访问私有发送参数
    friend class ::MotorPowerLimiter;  ///< 允许功率限制器访问私有成员以调整 PID 输出
};

/**
 * @class DJIMotorManager
 * @brief 大疆电机单例管理器
 * @details 负责电机的全局注册、自动 ID 分组发送及统一控制调度。
 *          大疆协议规定 4 个电机共享一个 CAN ID 进行控制，本类自动处理合并逻辑。
 */
class DJIMotorManager {
public:
    static constexpr uint8_t MAX_MOTOR_COUNT = 12;   ///< 系统支持的最大大疆电机总数
    static constexpr uint8_t SENDER_GROUP_COUNT = 12; ///< 3条CAN总线 * 每条4个发送ID

    /**
     * @brief 获取单例实例
     * @return DJIMotorManager&
     */
    static DJIMotorManager& Instance() {
        static DJIMotorManager instance;
        return instance;
    }

    /**
     * @brief 注册并初始化电机
     * @param config 电机初始参数
     * @return DJIMotor* 返回分配好的电机实例指针
     * @note 内部会自动根据 ID 计算发送分组（如 0x1ff, 0x200 等）
     */
    DJIMotor* Init(MotorInitConfig& config);

    /**
     * @brief 统一控制任务
     * @details 遍历所有已注册电机，执行 PID 计算。建议在 RTOS 控制任务中以 1KHz 运行
     */
    void ControlAll();

    /**
     * @brief 统一 CAN 发送任务
     * @details 合并各组电机电流值并触发物理总线发送，确保总线负载均衡
     */
    void TransmitAll();

private:
    /** @brief 私有构造函数，确保单例 */
    DJIMotorManager();

    /** @struct SenderGroup 内部发送分组定义 */
    struct SenderGroup {
        FDCAN_HandleTypeDef* can_bus = nullptr; ///< 物理总线句柄
        uint32_t can_id = 0;                    ///< 发送报文的标准 ID
        uint8_t tx_buff[8] = {0};               ///< 待发送的数据缓冲区
        bool active = false;                    ///< 该组是否有电机在运行
    };
    //std::vector：C++ 标准库（STL）中的动态数组。
    std::vector<DJIMotor*> motors_;                      ///< 所有注册电机的容器
    std::array<SenderGroup, SENDER_GROUP_COUNT> sender_groups_; ///< 静态分配的发送槽位
};

} // namespace Motor
