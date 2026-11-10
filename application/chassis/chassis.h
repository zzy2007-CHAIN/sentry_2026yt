// /**
//  * @file chassis.h
//  * @brief 全向轮底盘控制类
//  * @details 负责底盘的运动学解算、动力学控制、裁判系统功率限制以及超级电容管理。
//  *          采用右手坐标系：x轴向前为正，y轴向左为正，yaw轴逆时针旋转为正。
//  * @author
//  * @date 2026
//  * @version 1.0
//  */
//
// #ifndef __CHASSIS_H__
// #define __CHASSIS_H__
//
//
// #include "can_comm.h"
// #include "DJI.h"
// #include "robot_def.h"
// #include "PID.h"
// #include  "config.h"
// #include "message_center.h"
// #include "basic_math.h"
// //超级对抗赛
// //功率优先打表
// static const float chassis_power_first_power[10] = {
//             60.0f,
//             65.0f,
//             70.0f,
//             75.0f,
//             80.0f,
//             85.0f,
//             90.0f,
//             95.0f,
//             100.0f,
//             100.0f,};
//
// //血量优先打表
// static const float chassis_health_first_power[10] = {
//             45.0f,
//             50.0f,
//             55.0f,
//             60.0f,
//             65.0f,
//             70.0f,
//             75.0f,
//             80.0f,
//             90.0f,
//             100.0f,};
//
// /**
//  * @enum RefereeMode
//  * @brief 底盘功率分配模式
//  */
// enum class RefereeMode
// {
//     HEALTH_FIRST_POWER_MODE = 0, ///< 血量优先模式
//     POWER_FIRST_POWER_MODE = 1   ///< 功率优先模式
// };
//
// /**
//  * @enum Aimbot_State_e
//  * @brief 自瞄状态枚举
//  */
// enum class Aimbot_State_e
// {
//     AIM_OFFLINE = 0, //自瞄离线
//     AIM_LOST_TARGET = 1, //丢失目标
//     AIM_FIND_TARGET = 2, //发现目标
//     AIM_READY_TO_FIRE = 3, //发现并追踪到目标，自瞄准备就绪
// } ;
//
// /**
//  * @struct ChassisData
//  * @brief 底盘状态数据结构体
//  */
// struct ChassisData {
//     float real_vx;               ///< 底盘实际 x 方向速度 (m/s)
//     float real_vy;               ///< 底盘实际 y 方向速度 (m/s)
//     float real_omega;            ///< 底盘实际角速度 (rad/s)
//     float target_wheel_omega[4]; ///< 四轮目标角速度 (rad/s)
//     float target_wheel_current[4]; ///< 四轮目标控制电流
//     float real_wheel_omega[4];   ///< 四轮实际反馈角速度 (rad/s)
// };
//
// /**
//  * @class OmniWheelChassis
//  * @brief 全向轮底盘控制器类
//  * @details 包含底盘的控制逻辑、状态估计及电机管理
//  */
// class OmniWheelChassis {
// public:
//
//     static OmniWheelChassis& Instance()
//     {
//         static OmniWheelChassis instance; // 局部静态变量，线程安全的单例实现
//         return instance;
//     }
//
//     /**
//      * @brief 析构函数
//      */
//     ~OmniWheelChassis() = default;
//
//     /**
//      * @brief 初始化底盘硬件及配置
//      * @details 注册 DJI 电机、初始化 DM 电机、配置超级电容及裁判系统通信
//      */
//     void Init();
//
//     /**
//      * @brief 底盘控制主循环
//      * @details 应在 RTOS 任务中以固定频率调用（建议 1ms/1000Hz）
//      */
//     void Update();
//
//     /**
//      * @brief 直接更新底盘控制指令和云台相对底盘偏角
//      * @param command 遥控器生成的底盘控制指令
//      * @param yaw_offset 云台正方向相对底盘正方向的偏角，单位 rad，逆时针为正
//      * @note 单板控制时使用该接口，不依赖消息中心或上下板 CAN 通信。
//      */
//     void SetCommand(const Chassis_Ctrl_Cmd_s& command, float yaw_offset);
//
//     /** @brief 获取轮速里程计解算的底盘实际角速度，单位 rad/s */
//     float GetRealOmega() const { return data.real_omega; }
//
//     /** @brief 四个轮子在线位图，bit0~3 对应逻辑轮 LF、RF、RB、LB */
//     uint8_t GetOnlineWheelMask() const;
//
// private:
//
//
//     /**
//      * @brief 私有构造函数，初始化控制参数和 PID 常数
//      */
//     OmniWheelChassis();
//
//     /** @name 核心算法逻辑 */
//     /** @{ */
//
//     /** @brief 获取并解析控制命令 */
//     void UpdateInputs();
//
//     /** @brief 速度估计（正运动学解算） */
//     void EstimateSpeed();
//
//     /** @brief 运动学逆解算（将底盘速度分解到各轮子目标转速） */
//     void CalculateKinematics();
//
//     /** @brief 输出到动力学（根据速度误差计算目标力矩/电流） */
//     void Output_To_Dynamics();
//
//     /** @brief 动力学逆解算 */
//     void Dynamics_Inverse_Resolution();
//
//     /** @brief 功率限制与输出设定 */
//     void LimitOutput();
//
//     /** @brief 向云台回传数据 */
//     void TransmitChassisData();
//
//     /** @brief 更新裁判系统 UI 数据 */
//     void UpdateUI();
//
//     /** @brief 更新超级电容数据 */
//     void UpdataCapData();
//
//     /** @brief 安全检查：检测离线、堵转及急停状态 */
//     void SafetyCheck();
//     /** @} */
//
//     /** @brief 运动规划 */
//     void ChassisMotionPlan();
//
// private:
//
//     bool ChassisEnabled = false; ///< 底盘使能标志位, 紧急停止可能需要
//     Motor::DJIMotor* motors[4]{};      ///< 四个驱动电机实例 (LF, RF, RB, LB)
//     // SuperCap cap;             ///< 超级电容实例
//
//     Control::PID v_x_pid; ///< x 方向速度 PID 控制器
//     Control::PID v_y_pid; ///< y 方向速度 PID 控制器
//     Control::PID omega_pid;        ///< 角速度 PID 控制器
//     Control::PID follow_pid;       ///< 云台跟随 PID 控制器
//     Control::PID power_pid;        ///< 功率限制调整 PID
//
//     ChassisData data{};             ///< 底盘内部实时数据
//
//     Chassis_Ctrl_Cmd_s cmd{};       ///< 当前底盘控制命令
//     Chassis_Upload_Data_s feedback{}; ///< 待上传到底盘反馈的数据
//     CanComm<Chassis_Upload_Data_s, Chassis_Ctrl_Cmd_s> can_comm; ///< CAN 上下板通信实例
//
//     float chassis_vx = 0.0f;    ///< 经过解析后的目标 x 方向速度 (m/s)
//     float chassis_vy = 0.0f;    ///< 经过解析后的目标 y 方向速度 (m/s)
//     float chassis_omega = 0.0f; ///< 经过解析后的目标 角速度 (rad/s)
//     float force_x = 0.0f;        ///< x 方向控制输出,单位为安培 (A)，这个是由PID最终输出的单位决定
//     float force_y = 0.0f;        ///< y 方向控制输出，单位为安培 (A)，这个是由PID最终输出的单位决定
//     float torque_w = 0.0f;       ///< 旋转控制输出，单位为安培 (A)，这个是由PID最终输出的单位决定
//
//     /** @name 几何常量定义 */
//     /** @{ */
//     static constexpr float Wheel_To_Core_Distance = 0.3f; ///< 轮距中心长度 (m)
//     static constexpr float Wheel_Radius = 0.05f;              ///< 轮子半径 (m)
//     /** @} */
//
//     float power_max_limit = 80.0f; ///< 当前允许的最大功率 (W)
//     RefereeMode Chassis_Referee_Mode = RefereeMode::HEALTH_FIRST_POWER_MODE;
//
//     // Class_Queue<float, 15> Bullet_Speed_Queue; //弹速队列
//     // uint32_t MAX_Bullet_Speed_Queue_Size = 10; //弹速队列最大长度
//     // float Bullet_Speed_Queue_Sum = 0.0f; //弹速队列之和
//     // float Bullet_Speed_Average = 0.0f; //弹速平均数
//     //
//     // // 斜坡函数底盘速度x
//     // Class_Slope Slope_Speed_X;
//     //
//     // // 斜坡函数底盘速度y
//     // Class_Slope Slope_Speed_Y;
//     //
//     // // 斜坡函数底盘角速度
//     // Class_Slope Slope_Omega;
//
//     // 底盘解算方向对底盘速度的前馈(相当于相位差的时间)
//     float Chassis_Omega_Feedforward = 0.00f;
//
//     // 轮向电机动摩擦阻力电流值
//     float Dynamic_Resistance_Wheel_Current[4] = {0.0f,
//                                                  0.0f,
//                                                  0.0f,
//                                                  0.0f};
//
//     // 电机摩擦阻力连续化的角速度阈值
//     float Wheel_Resistance_Omega_Threshold = 1.0f;
//
//     // 防单轮超速系数
//     float Wheel_Speed_Limit_Factor = 0.7f;
//
//     // 未启用功率控制时先限制单个 M3508 的输出电流，实车调试稳定后再逐步放宽
//     static constexpr float Wheel_Current_Limit = 5.0f;
//
//     // yaw轴和底盘正方向的偏移角度，弧度制
//     float Yaw_Offset = 0.0f;
//
//     // 标记上一控制周期是否处于小陀螺停车刹车态，用于切换斜坡规划坐标系时同步内部状态
//     bool last_cycle_rotate_stop_braking = false;
// };
//
//
// #endif // CHASSIS_H
