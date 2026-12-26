/**
 * @file boost.h
 * @brief 2006 拨弹盘（供弹机构）控制模块的接口声明。
 *
 * 本模块通过 M2006 电机驱动拨弹盘，接收 Shoot_Ctrl_Cmd_s 控制命令，
 * 支持停止、连发、单发和反转四种模式，并在电流持续超过阈值时执行
 * 堵转确认与回退处理。电机角度环和速度环由 DJIMotor 底层实现，本类
 * 负责维护连续累加的目标角度并推进堵转状态机。
 *
 * 典型使用流程：
 *   - 启动时调用 Init()；
 *   - 每个控制周期通过 SetCommand() 写入最新发射命令；
 *   - 通过 SetEnable() 允许或禁止拨弹盘响应命令；
 *   - 周期调用 RunControl(dt) 完成更新、控制计算和 CAN 发送。
 */
#ifndef SENTRY_YT2026_BOOSTER_H
#define SENTRY_YT2026_BOOSTER_H

#include "DJI.h"
#include "robot_def.h"
#include "arm_math.h"
#include <cstdint>

/**
 * @namespace Booster_2006
 * @brief 拨弹盘模块对外共享的数据类型。
 */
namespace Booster_2006
{
    /**
     * @enum State
     * @brief 拨弹盘堵转检测状态机的状态。
     */
    enum class State : uint8_t
    {
        NORMAL = 0, ///< 正常运行：持续监测电机电流。
        JAM,        ///< 已判定堵转，等待下一控制周期进入确认阶段。
        CONFIRM,    ///< 确认堵转，下一控制周期建立回退目标并进入处理阶段。
        PROCESS     ///< 处理阶段：在 JAM_PROCESS_TIME 内保持回退目标，超时后回到正常。
    };

    /**
     * @struct Data
     * @brief 拨弹盘的反馈与内部状态快照。
     * @note 该结构由 boost 内部持续更新，外部通过 boost::GetData() 只读访问。
     */
    struct Data
    {
        float angle = 0.0f;        ///< 拨弹盘电机连续角度（转子侧累计值），单位 rad。
        float speed = 0.0f;        ///< 拨弹盘电机角速度（转子侧），单位 rad/s。
        float current = 0.0f;      ///< 拨弹盘电机实际电流，单位 A。
        float target_angle = 0.0f; ///< 当前角度环目标角度（连续累计值），单位 rad。
        State state = State::NORMAL; ///< 当前堵转检测状态。
        bool online = false;       ///< 最新电机反馈是否在线，由 UpdateMeasure() 刷新。
    };
}

/**
 * @class boost
 * @brief 基于 M2006 的拨弹盘控制单例。
 *
 * 控制器采用“角度外环 + 速度内环”的串级 PID：本类维护连续累加的目标角度
 * target_angle，DJIMotor 底层根据该目标完成角度环与速度环计算。RunControl()
 * 在一个控制周期内先执行 Update()，再调用一次 motor->ControlTick() 并通过
 * DJIMotorManager 统一发送 CAN 数据。
 *
 * 连发模式下目标角度按 command.shoot_rate * dt 持续积分；单发模式下仅在
 * 从其他模式切换到单发时增加 ONE_BULLET_ANGLE，因此持续保持单发命令不会
 * 重复拨弹。堵转处理按 NORMAL -> JAM -> CONFIRM -> PROCESS -> NORMAL
 * 的状态顺序执行。
 *
 * @note 常规控制流程只需调用 RunControl()，该函数内部已经调用 Update()，
 *       不要再额外调用 Update()，否则会重复推进目标角度和堵转计时。
 */
class boost
{
public:
    /**
     * @brief 获取控制器的全局唯一实例。
     * @return boost 单例引用。
     */
    static boost& Instance()
    {
        static boost instance;
        return instance;
    }

    /**
     * @brief 默认析构函数。
     * @note 这里不显式释放 motor 指向的电机对象。
     */
    ~boost() = default;

    /**
     * @brief 初始化拨弹盘电机及角度/速度串级控制器。
     * @details 仅在首次调用时执行初始化，重复调用直接返回。若电机注册失败，
     *          则 initialized 保持为 false，后续控制函数不会操作电机。
     */
    void Init();

    /**
     * @brief 执行一个控制周期的完整控制流程。
     * @param dt 控制周期，单位 s，默认 1 ms。
     * @details 依次完成反馈更新、命令解析、目标角度计算、堵转状态更新、
     *          电机 ControlTick() 计算以及 CAN 报文统一发送。
     * @note 本函数内部已经调用 Update()，正常控制流程无需在外部再次调用 Update()。
     */
    void RunControl(float dt = 0.001f);

    /**
     * @brief 刷新反馈并更新目标角度与堵转状态。
     * @param dt 控制周期，单位 s，默认 1 ms；非法值会被 UpdateTarget() 忽略。
     * @note 本函数不执行 motor->ControlTick()，也不发送 CAN 数据。外部若已调用
     *       RunControl()，无需再单独调用本函数。
     */
    void Update(float dt = 0.001f);

    /**
     * @brief 保存上层下发的发射控制命令。
     * @param command 最新发射命令，包含发射模式、拨弹盘模式、射频和使能标志。
     * @note 命令在下一个控制周期的 UpdateTarget() 中生效。
     */
    void SetCommand(const Shoot_Ctrl_Cmd_s& command);

    /**
     * @brief 允许或禁止拨弹盘响应发射命令。
     * @param enable true 允许响应命令；false 立即停止输出并复位堵转状态。
     * @details 重新使能时会以当前角度作为目标角度基准，避免从使能前的旧目标
     *          开始追赶；真正驱动电机还取决于有效发射命令和电机在线状态。
     */
    void SetEnable(bool enable);

    /**
     * @brief 查询拨弹盘当前是否处于实际驱动状态。
     * @return true 表示电机输出已使能；false 表示未使能。
     * @note 该状态不同于 SetEnable(true)：仅允许响应命令时尚未真正使能电机。
     */
    bool IsEnabled() const
    {
        return enabled;
    }

    /**
     * @brief 查询拨弹盘电机反馈是否在线。
     * @return true 表示已初始化、电机存在且 DJIMotor 报告在线。
     */
    bool IsOnline() const;

    /**
     * @brief 查询拨弹盘是否具备控制条件。
     * @return true 表示在线且角度、速度、电流反馈均为有限数值。
     * @note 反馈异常时返回 false，控制流程会停止电机输出。
     */
    bool IsReady() const;

    /**
     * @brief 获取拨弹盘反馈与状态快照。
     * @return Booster_2006::Data 的只读引用；内容每个控制周期刷新。
     */
    const Booster_2006::Data& GetData() const
    {
        return data;
    }

    /**
     * @brief 获取当前堵转检测状态。
     * @return 当前状态值，等价于 GetData().state。
     */
    Booster_2006::State GetState() const
    {
        return data.state;
    }

    /*
     * M2006 减速比为 36，拨弹盘一圈有 8 个弹位。
     * 这是电机转子侧每发对应的目标角度。
     */
    static constexpr float LOADER_GEAR_RATIO = 36.0f;         ///< M2006 电机与拨弹盘之间的减速比。
    static constexpr float BULLET_COUNT_PER_ROUND = 8.0f;     ///< 拨弹盘每转一圈的弹位数（发/圈）。
    static constexpr float except_gear = 17.0f / 43.0f;       ///< 拨弹机构附加齿轮组的传动比，参与单发角度换算。

    /**
     * @brief 单发所需的电机转子目标角度，单位 rad。
     * @details 根据电机减速比、每圈弹位数和附加齿轮传动比计算得到。
     */
    static constexpr float ONE_BULLET_ANGLE =
        2.0f * PI * LOADER_GEAR_RATIO /
        (BULLET_COUNT_PER_ROUND * except_gear);


    /*
     * 反转速度，单位为电机转子 rad/s。
     */
    static constexpr float BOOST_REVERSE_SPEED = 15.0f; ///< 反转模式下用于积分目标角度的正值速度，单位 rad/s，实际转向由电机与机构安装决定。

private:
    /**
     * @brief 私有默认构造函数，确保只能通过 Instance() 获取实例。
     */
    boost() = default;

    /** @brief 禁止拷贝构造，避免破坏单例语义和电机资源归属。 */
    boost(const boost&) = delete;
    /** @brief 禁止拷贝赋值，避免破坏单例语义和电机资源归属。 */
    boost& operator=(const boost&) = delete;

    /**
     * @brief 从电机管理器读取最新反馈并更新 data。
     * @details 电机离线时清除在线标志并关闭使能，防止使用失效反馈继续控制。
     */
    void UpdateMeasure();

    /**
     * @brief 根据当前命令和拨弹盘模式更新目标角度。
     * @param dt 控制周期，单位 s；非正数或非有限值时不更新目标。
     * @details 支持连发、单发、反转和停止四种模式，并处理发射关闭及
     *          进入/退出模式时的目标角度基准切换。
     */
    void UpdateTarget(float dt);

    /**
     * @brief 推进堵转检测与回退状态机。
     * @param dt 控制周期，单位 s。
     * @details 正常状态下统计电流超过 JAM_CURRENT_THRESHOLD 的持续时间；
     *          确认堵转后在 PROCESS 阶段保持回退目标 JAM_BACK_ANGLE。
     */
    void UpdateJamState(float dt);

    /**
     * @brief 根据命令使能、反馈有效性和电机工作状态检查控制条件。
     * @details 不满足条件时将 enabled 置为 false，电机离线时同时关闭电机输出。
     */
    void SafetyCheck();

    /**
     * @brief 按目标速度对目标角度进行积分。
     * @param speed 目标速度，单位 rad/s，转子侧。
     * @param dt 积分时间，单位 s。
     */
    void SetTargetSpeed(float speed, float dt);

    bool Run(loader_mode_e mode, float dt, float speed_ref) const;
    void UpdateTarget(loader_mode_e mode, float dt);
    void ApplyMotorReference(loader_mode_e mode, float speed_ref,
                             Booster_2006::State jam_state_before);

    Motor::DJIMotor* motor = nullptr; ///< 拨弹盘电机指针，由 DJIMotorManager 创建和持有；初始化失败时为空。

    Booster_2006::Data data{};        ///< 反馈与状态快照，供外部读取。
    Shoot_Ctrl_Cmd_s command{};       ///< 最新保存的发射控制命令。

    bool initialized = false;  ///< Init() 是否已成功完成电机初始化。
    bool enabled = false;      ///< 电机输出是否实际允许使能。
    bool command_enable = false; ///< 上层是否允许拨弹盘响应发射命令（由 SetEnable() 设置）。

    loader_mode_e last_load_mode = LOAD_STOP; ///< 上一控制周期的拨弹盘模式，用于单发上升沿判断。

    float target_angle = 0.0f; ///< 内部维护的连续目标角度，单位 rad；与 data.target_angle 同步。
    float jam_time = 0.0f;     ///< 电流超过堵转阈值的累计持续时间，单位 s。
    float process_time = 0.0f; ///< 处于 PROCESS 状态的时间累计值，单位 s。


    /*
     * 堵转判断阈值，图片中的参考值为 9.5 A。
     */
    static constexpr float JAM_CURRENT_THRESHOLD = 9.5f; ///< 堵转电流阈值（按电流绝对值判断），单位 A。

    /*
     * 堵转持续 0.3 s 后进入确认状态。
     */
    static constexpr float JAM_CONFIRM_TIME = 0.3f; ///< 电流持续超过阈值多久后判定堵转，单位 s。

    /*
     * 堵转时向回退的电机角度。
     * 该值需要根据机构实际调试。
     */
    static constexpr float JAM_BACK_ANGLE =
        1.4*2.0f * PI * LOADER_GEAR_RATIO /
        (BULLET_COUNT_PER_ROUND * except_gear);

    /*
     * 处理状态持续时间。
     */
    static constexpr float JAM_PROCESS_TIME = 0.2f; ///< PROCESS 状态保持回退目标的时间，单位 s。
    static constexpr float ANGLE_MAX_SPEED = 1600.0f;    ///< 角度外环最大速度输出，单位 rad/s。
    static constexpr float SPEED_MAX_CURRENT = 10.0f;  ///< 速度内环最大电流输出，单位 A。
};

#endif //SENTRY_YT2026_BOOSTER_H
