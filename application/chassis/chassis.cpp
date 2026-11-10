// /**
//  * @file chassis.cpp
//  * @brief 全向轮底盘控制器实现
//  */
//
// #include "chassis.h"
// #include <algorithm>
// #include <cmath>
// #include <cstring>
//
//
// // /***************************裁判系统相关变量***********************************/
// // InteractiveInfo g_robot_status;
// // RefereeCore     g_referee_core;
// // RefereeUI       g_referee_ui;
// // bool ui_started = false;
// // /***************************裁判系统相关变量***********************************/
// //
// //
// // static uint8_t Robot_Level = 1;
//
// /**************************调试使用变量***********************************/
//
// float target_vx = 0;
// float target_vy = 0;
// float kp = 0;
// float ki = 0;
// float kd = 0;
// float target_wheel_current[4];
// float real_vx = 0;
// float real_vy = 0;
// float offset_angle;
//
// /**************************调试使用变量***********************************/
//
// OmniWheelChassis::OmniWheelChassis()
// : can_comm({
//           .can_config = {
//               .can_handle = &hfdcan3,
//               .tx_id = 0x114,
//               .rx_id = 0x116,
//           },
//           .daemon_reload = 10,
//       })
// {
//
//     // 底盘速度环：目标速度(m/s 或 rad/s) -> 输出力/力矩(A)。
//     // 以下 kp 为保守起步值，需实车整定；max_out 保持原有量级。
//     Control::PID::Config pid_config =
//     {
//         .kp = 12.0f,
//         .ki = 0.0f,
//         .kd = 0.0f,
//         .kf = 0.0f,
//         .max_out = 50.0f,
//         .dead_band = 0.0f,
//         .improve_flags = Control::PID::IntegralLimit | Control::PID::DerivativeOnMeas | Control::PID::TrapezoidIntegral,
//         .integral_limit = 8.0f,
//     };
//     v_x_pid.Init(pid_config);
//
//     pid_config =
//     {
//         .kp = 12.0f,
//         .ki = 0.0f,
//         .kd = 0.0f,
//         .kf = 0.0f,
//         .max_out = 50.0f,
//         .dead_band = 0.0f,
//         .improve_flags = Control::PID::IntegralLimit | Control::PID::DerivativeOnMeas | Control::PID::TrapezoidIntegral,
//         .integral_limit = 8.0f,
//     };
//     v_y_pid.Init(pid_config);
//
//     pid_config =
//     {
//         .kp = 5.0f,
//         .ki = 0.0f,
//         .kd = 0.0f,
//         .kf = 0.0f,
//         .max_out = 20.0f,
//         .dead_band = 0.0f,
//         .improve_flags = Control::PID::IntegralLimit | Control::PID::DerivativeOnMeas | Control::PID::TrapezoidIntegral,
//         .integral_limit = 5.0f,
//     };
//     omega_pid.Init(pid_config);
//
//     pid_config =
//     {
//         .kp = 5.0f,
//         .ki = 0.0f,
//         .kd = 0.1f,
//         .kf = 0.0f,
//         .max_out = 5.0f,
//         .dead_band = 0.04f,
//         .improve_flags = Control::PID::IntegralLimit | Control::PID::DerivativeOnMeas | Control::PID::TrapezoidIntegral,
//         .integral_limit = 0.0f,
//     };
//     follow_pid.Init(pid_config);
//
//     // pid_config =
//     // {
//     //     .kp = 1.0f,
//     //     .ki = 0.0f,
//     //     .kd = 0.0f,
//     //     .kf = 0.0f,
//     //     .max_out = 10.0f,
//     //     .dead_band = 0.0f,
//     //     .improve_flags = Control::PID::IntegralLimit | Control::PID::DerivativeOnMeas | Control::PID::TrapezoidIntegral,
//     //     .integral_limit = 0.0f,
//     // };
//     // power_pid.Init(pid_config);
//
// }
//
// void OmniWheelChassis::Init()
// {
//     auto& manager = Motor::DJIMotorManager::Instance();
//
//     // 1. 初始化四个全向轮驱动电机 (M3508)
//     Motor::MotorInitConfig wheel_conf = {
//         .motor_type = Motor::MotorType::M3508,
//         .controller_setting = {
//             .outer_loop_type = Motor::LoopType::OPEN_LOOP,                                      // 底盘最外层电流闭环
//             .close_loop_type_mask = static_cast<uint8_t>(Motor::LoopType::OPEN_LOOP),          // 底盘通常工作在电流
//             .feedforward_mask = Motor::FeedforwardType::CURRENT,                                 // 启用电流前馈
//             .motor_reverse_flag = Motor::Direction::NORMAL,                                      // 根据安装方向设置电机正反转
//             .feedback_reverse_flag = Motor::Direction::NORMAL,                                   // 根据安装方向设置反馈
//             .angle_feedback_source = Motor::FeedbackSource::MOTOR_FEED,                          // 角度反馈来自电机自身
//             .speed_feedback_source = Motor::FeedbackSource::MOTOR_FEED,                          // 速度反馈来自电机自身
//         },
//         .speed_pid_config = {
//             .kp = 0.0f,
//             .ki = 0.0f,
//             .kd = 0.0f,
//             .kf = 0.0f,
//             .max_out = 0.0f,
//             .dead_band = 0.0f,
//             .improve_flags = Control::PID::IntegralLimit |Control::PID::DerivativeOnMeas | Control::PID::TrapezoidIntegral,
//             .integral_limit = 0.0f,
//         },
//         .can_config = {
//             .can_handle = &hfdcan1,
//             .tx_id = 1,
//             .rx_id = 0x201, // M3508的反馈ID通常为0x200 + 电机ID
//         },
//         // .power_limit_mode = Motor::PowerLimitStatus::LIMITED,
//     };
//
//     // 从左前轮开始顺时针编号，逻辑顺序为 LF、RF、RB、LB。
//     uint8_t tx_ids[4] = {1, 2, 3, 4};
//     for (int i = 0; i < 4; ++i)
//     {
//         wheel_conf.can_config.tx_id = tx_ids[i];
//         motors[i] = manager.Init(wheel_conf);
//     }
//
//
//     // // 3. 初始化超级电容
//     // SuperCap::Config cap_conf = {
//     //     .enableDCDC = true,
//     //     .systemRestart = false,
//     //     .clearError = true,
//     //     .enableActiveChargingLimit = true,
//     //     .useNewFeedback = true,
//     //     .can_config = {
//     //         .can_handle = &hfdcan1,
//     //         .tx_id = 0x61,
//     //         .rx_id = 0x52,
//     //     }
//     // };
//     // // ... 此处填充电容配置 ...
//     // cap.Init(cap_conf);
//     //
//     // g_referee_core.Init(&huart1);
//     // g_referee_ui.Init(&g_referee_core);
//     // RefereeTask::Instance().Init(&g_referee_core, &g_referee_ui, &g_robot_status);// 裁判系统初始化,会同时初始化UI
//     //
//     // Slope_Speed_X.Init(3.0f / 1000.0f, 60.0f / 1000.0f, Slope_First_REAL);
//     // Slope_Speed_Y.Init(3.0f / 1000.0f, 60.0f / 1000.0f, Slope_First_REAL);
//     // Slope_Omega.Init(10.0f / 1000.0f, 20.0f / 1000.0f, Slope_First_REAL);
//
//     /************** 调试使用 ***************/
//
//     /************** 调试使用 ***************/
//
//     // Bullet_Speed_Queue_Sum = 23.0f;
//     // Bullet_Speed_Queue.Push(23.0f);//给队列一个初始值
//
// }
//
// void OmniWheelChassis::SetCommand(const Chassis_Ctrl_Cmd_s& command, float yaw_offset)
// {
//     cmd = command;
//
//     if (std::isfinite(yaw_offset))
//     {
//         // remainder 将角度约束到 [-PI, PI]，便于坐标变换和底盘跟随。
//         Yaw_Offset = std::remainder(yaw_offset, 2.0f * PI);
//     }
//     else
//     {
//         Yaw_Offset = 0.0f;
//     }
// }
//
// uint8_t OmniWheelChassis::GetOnlineWheelMask() const
// {
//     uint8_t mask = 0;
//     for (uint8_t i = 0; i < 4; ++i)
//     {
//         if (motors[i] != nullptr &&
//             motors[i]->GetOnlineStatus() == Motor::OnlineState::ONLINE)
//             mask |= static_cast<uint8_t>(1U << i);
//     }
//     return mask;
// }
//
// void OmniWheelChassis::Update()
// {
//     // follow_pid.Set_Kp(kp);
//     // follow_pid.Set_Ki(ki);
//     // follow_pid.Set_Kd(kd);
//     // 获取最新控制指令
//     UpdateInputs();
//     // 安全检查与使能控制
//     SafetyCheck();
//     // 状态估计（解算实际运动速度）
//     EstimateSpeed();
//     //底盘整体运动规划
//     ChassisMotionPlan();
//     // 运动学逆解算：得到目标轮速
//     CalculateKinematics();
//     // 动力学控制：根据速度误差计算驱动力
//     Output_To_Dynamics();
//     // 动力学逆解算：得到目标轮电流
//     Dynamics_Inverse_Resolution();
//
//     for (int i = 0; i < 4; ++i) {
//         motors[i]->SetRef(data.target_wheel_current[i]);
//     }
//     // // 进行功率控制并给电机发送控制指令
//     // LimitOutput();
//
//     // UI更新
//     // UpdateUI();
//
//     //向云台反馈数据
//     TransmitChassisData();
//
//     //更新超级电容数据
//     // UpdataCapData();
//
//
// }
// void OmniWheelChassis::UpdateInputs()
// {
//     static uint32_t last_rx_tick = 0;
//     static bool received = false;
//
//     const uint32_t irq = __get_PRIMASK();
//     __disable_irq();
//     const bool updated = can_comm.Get(cmd);
//     __set_PRIMASK(irq);
//
//     const uint32_t now = HAL_GetTick();
//     if (updated)
//     {
//         last_rx_tick = now;
//         received = true;
//     }
//
//     if (!received || now - last_rx_tick > 100U)
//         cmd = {}; // chassis_mode 为 CHASSIS_ZERO_FORCE
//
//     Yaw_Offset = cmd.offset_angle * (DEG_TO_RAD / 100.0f);
// }
//
// // void OmniWheelChassis::UpdateInputs()
// // {
// //     // 从消息中心获取订阅的底盘命令数据
// // #ifdef ONE_BOARD
// //     SubGetMessage(chassis_sub, &cmd);
// // #endif
// //
// // #ifdef CHASSIS_BOARD
// //     can_comm.Get(cmd);
// // #endif
// //
// //     //处理一下yaw轴偏置
// //     Yaw_Offset = (cmd.offset_angle + 6) * DEG_TO_RAD; // 将偏移角度转换为弧度，48度是为了让正前方对应0度，具体数值根据实际安装与上位机发送数据调整
// //     Yaw_Offset = Math_Modulus_Normalization(Yaw_Offset, 2 * PI); // 确保偏移角在合理范围内，防止异常值导致控制失效
// //
// //     if (cmd.UI_reset)
// //         ui_started = true;
// //
// //     Robot_Level = g_referee_core.GetGameRobotState().robot_level;//得到当前机器人等级
// //     if (Robot_Level == 0) Robot_Level = 1;//如果裁判系统没有数据，默认等级为1
// //
// // }
//
// void OmniWheelChassis::EstimateSpeed()
// {
//     // 获取电机反馈转速 (rad/s)
//     for (int i = 0; i < 4; ++i)
//     {
//         data.real_wheel_omega[i] = motors[i]->GetMeasure().shaft_speed_rads;
//     }
//     // 正运动解算：计算底盘中心实际速度
//     data.real_vx = (+data.real_wheel_omega[0] - data.real_wheel_omega[1] - data.real_wheel_omega[2] + data.real_wheel_omega[3]) * sqrt(2.0f) * Wheel_Radius / 4.0f;
//     data.real_vy = (-data.real_wheel_omega[0] - data.real_wheel_omega[1] + data.real_wheel_omega[2] + data.real_wheel_omega[3]) * sqrt(2.0f) * Wheel_Radius / 4.0f;
//     data.real_omega = -(data.real_wheel_omega[0] + data.real_wheel_omega[1] + data.real_wheel_omega[2] + data.real_wheel_omega[3] ) * Wheel_Radius / (4.0f * Wheel_To_Core_Distance);
// }
//
// void OmniWheelChassis::Output_To_Dynamics()
// {
//     v_x_pid.Set_Target(chassis_vx);
//     v_x_pid.Set_Measure(data.real_vx);
//     force_x = v_x_pid.calculate();
//
//     real_vx = data.real_vx;
//
//     v_y_pid.Set_Target(chassis_vy);
//     v_y_pid.Set_Measure(data.real_vy);
//     force_y = v_y_pid.calculate();
//     real_vy = data.real_vy;
//
//     omega_pid.Set_Target(chassis_omega);
//     omega_pid.Set_Measure(data.real_omega);
//     torque_w = omega_pid.calculate();
//
// }
//
// void OmniWheelChassis::Dynamics_Inverse_Resolution()
// {
//     //既然这里输出的是电流，就不让他乘以轮子半径了，不然单位就太奇怪了
//     data.target_wheel_current[0] = (+force_x * sqrt(2.0f) / 4 - force_y * sqrt(2.0f) / 4 - torque_w / Wheel_To_Core_Distance / 4);// * Wheel_Radius; //
//     data.target_wheel_current[1] = (-force_x * sqrt(2.0f) / 4 - force_y * sqrt(2.0f) / 4 - torque_w / Wheel_To_Core_Distance / 4);// * Wheel_Radius; //
//     data.target_wheel_current[2] = (-force_x * sqrt(2.0f) / 4 + force_y * sqrt(2.0f) / 4 - torque_w / Wheel_To_Core_Distance / 4);// * Wheel_Radius; //
//     data.target_wheel_current[3] = (+force_x * sqrt(2.0f) / 4 + force_y * sqrt(2.0f) / 4 - torque_w / Wheel_To_Core_Distance / 4);// * Wheel_Radius; //
//
//     memcpy(target_wheel_current, data.target_wheel_current, sizeof(target_wheel_current));
//     for (uint8_t i = 0; i < 4; ++i)
//     {
//         data.target_wheel_current[i] += Wheel_Speed_Limit_Factor * (data.target_wheel_omega[i] - data.real_wheel_omega[i]);
//         // 动摩擦阻力前馈
//         if (data.target_wheel_omega[i] > Wheel_Resistance_Omega_Threshold)
//         {
//             data.target_wheel_current[i] += Dynamic_Resistance_Wheel_Current[i];
//         }
//         else if (data.target_wheel_omega[i] < -Wheel_Resistance_Omega_Threshold)
//         {
//             data.target_wheel_current[i] -= Dynamic_Resistance_Wheel_Current[i];
//         }
//         else
//         {
//             data.target_wheel_current[i] += data.target_wheel_omega[i] / Wheel_Resistance_Omega_Threshold * Dynamic_Resistance_Wheel_Current[i];
//         }
//
//         data.target_wheel_current[i] = std::clamp(data.target_wheel_current[i],
//                                                   -Wheel_Current_Limit,
//                                                   Wheel_Current_Limit);
//     }
// }
//
// void OmniWheelChassis::CalculateKinematics()
// {
//     data.target_wheel_omega[0] = ((+chassis_vx - chassis_vy) * sqrt(2.0f) / 2.0f - chassis_omega * Wheel_To_Core_Distance) / Wheel_Radius;
//     data.target_wheel_omega[1] = ((-chassis_vx - chassis_vy) * sqrt(2.0f) / 2.0f - chassis_omega * Wheel_To_Core_Distance) / Wheel_Radius;
//     data.target_wheel_omega[2] = ((-chassis_vx + chassis_vy) * sqrt(2.0f) / 2.0f - chassis_omega * Wheel_To_Core_Distance) / Wheel_Radius;
//     data.target_wheel_omega[3] = ((+chassis_vx + chassis_vy) * sqrt(2.0f) / 2.0f - chassis_omega * Wheel_To_Core_Distance) / Wheel_Radius;
// }
//
// // void OmniWheelChassis::LimitOutput()
// // {
// //     // 功率限制逻辑：结合超级电容与裁判系统数据
//     // if (g_referee_core.IsOnline() == true)
//     //     power_max_limit = g_referee_core.GetGameRobotState().chassis_power_limit;//得到当前功率上限
//     // else
//     // {
//     //     if (Chassis_Referee_Mode == RefereeMode::HEALTH_FIRST_POWER_MODE)
//     //     {
//     //         //超级对抗赛
//     //         power_max_limit = chassis_health_first_power[Robot_Level - 1];
//     //     }
//     //     else if (Chassis_Referee_Mode == RefereeMode::POWER_FIRST_POWER_MODE)
//     //     {
//     //         //超级对抗赛
//     //         power_max_limit = chassis_power_first_power[Robot_Level - 1];
//     //     }
//     //
//     // }
//     //
//     // float power_max = power_max_limit; //power_max_limit 用于存储原始的最大功率，power_max用于后续功率控制计算
//
//     // if (cap.IsOnline() == true)
//     // {
//     //     float chassisPower = cap.GetMsg().chassisPower;
//     //     power_pid.Set_Target(g_referee_core.GetGameRobotState().chassis_power_limit);
//     //     power_pid.Set_Measure(chassisPower);
//     //     power_pid.calculate();
//     //     power_max += power_pid.Get_Output();
//     // }
//     // else if (g_referee_core.IsOnline() == true)
//     // {
//     //     float chassis_buffer_energy = g_referee_core.GetPowerHeatData().buffer_energy;
//     //
//     //
//     //     if (chassis_buffer_energy < 10)
//     //         power_max = 0.5f * power_max;//最后一个参数是理想的缓冲能量剩余量
//     //     else if (chassis_buffer_energy < 45.0f)
//     //     {
//     //         // 线性降功率，缓冲能量越少，给的功率越小
//     //         float factor = (chassis_buffer_energy - 10.0f) / 35.0f; // 0.0 ~ 1.0
//     //         power_max = power_max * (0.5f + 0.5f * factor);
//     //     }
//     //
//     //     Math_Constrain(&power_max, 25.0f, 160.0f);
//     // }
//
//
//     // if (cap.IsOnline() == true && cap.GetMsg().capEnergyPercentage > 15.0f && cmd.superpower_flag == true)
//     // {
//     //     MotorPowerLimiter::Instance().setMaxPower(power_max + 65);
//     // }
//     // else
//     // {
//     //     if (power_max < 0.0f)
//     //         power_max = 0.0f;
//     //     MotorPowerLimiter::Instance().setMaxPower(power_max);
//     // }
//
//     // for (int i = 0; i < 4; ++i) {
//     //     motors[i]->SetRef(data.target_wheel_current[i]);
//     // }
// // }
//
// void OmniWheelChassis::SafetyCheck() {
//     // 离线检测或急停标志位判断
//     bool offline = false;
//     for (auto m : motors)
//     {
//         if (m->GetOnlineStatus() == Motor::OnlineState::OFFLINE)
//             offline = true;
//     }
//
//     if (offline || cmd.chassis_mode == CHASSIS_ZERO_FORCE)
//     {
//         for (auto m : motors)
//             m->SetEnable(false);
//         v_x_pid.SetIntegral(0);
//         v_y_pid.SetIntegral(0);
//         omega_pid.SetIntegral(0);
//     }
//     else
//     {
//         for (auto m : motors)
//             m->SetEnable(true);
//     }
//
//     if (cmd.reset_flag == true)//异常情况软件复位
//     {
//         __set_FAULTMASK(1);//关闭所有中断
//         NVIC_SystemReset();//软件复位
//     }
// }
// //
// // void OmniWheelChassis::UpdateUI()
// // {
// //     switch (cmd.chassis_mode)
// //     {
// //         case 0:
// //             g_robot_status.chassis_mode = CHASSIS_ZERO_FORCE;
// //             break;
// //         case 1:
// //             g_robot_status.chassis_mode = CHASSIS_ROTATE;
// //             break;
// //         case 2:
// //             g_robot_status.chassis_mode = CHASSIS_FOLLOW_GIMBAL_YAW;
// //             break;
// //         case 3:
// //             g_robot_status.chassis_mode = CHASSIS_NO_FOLLOW;
// //             break;
// //         default:
// //             g_robot_status.chassis_mode = CHASSIS_ZERO_FORCE;
// //             break;
// //     }
// //
// //     switch (cmd.gimbal_mode)
// //     {
// //         case 0:
// //         g_robot_status.gimbal_mode = GIMBAL_ZERO_FORCE;
// //         break;
// //         case 1:
// //         g_robot_status.gimbal_mode = GIMBAL_GYRO_MODE;
// //         break;
// //         case 2:
// //         g_robot_status.gimbal_mode = GIMBAL_VISION;
// //         break;
// //         case 3:
// //         g_robot_status.gimbal_mode = GIMBAL_TIGHTEN;
// //         break;
// //         default:
// //         break;
// //
// //     }
// //
// //     g_robot_status.chassis_power_data.chassis_power_mx = cap.GetMsg().chassisPower;
// //     g_robot_status.chassis_power_data.super_cap_energy = cap.GetMsg().capEnergyPercentage;
// //
// //     if (cmd.bullet_speed < 25 && cmd.bullet_speed >= 22)
// //         g_robot_status.bullet_speed = SMALL_AMU_22;
// //     else if (cmd.bullet_speed < 22 && cmd.bullet_speed >= 20)
// //         g_robot_status.bullet_speed = SMALL_AMU_20;
// //     else if (cmd.bullet_speed < 20 && cmd.bullet_speed >= 18)
// //         g_robot_status.bullet_speed = SMALL_AMU_18;
// //     else if (cmd.bullet_speed < 18)
// //         g_robot_status.bullet_speed = SMALL_AMU_15;
// //     else
// //         g_robot_status.bullet_speed = SMALL_AMU_22;//默认值
// //
// //     if (cmd.friction_mode == true)
// //         g_robot_status.friction_mode = FRICTION_ON;
// //     else
// //         g_robot_status.friction_mode = FRICTION_OFF;
// //
// //     // 更新当前ui显示的自瞄模式
// //     g_robot_status.load_mode = static_cast<loader_mode_e>(cmd.loader_mode);
// //     g_robot_status.aimbot_mode = cmd.aimbot_mode;
// //
// //     // 自瞄状态映射：未发现目标=丢失目标，发现目标后根据距离状态区分“发现”与“就绪”
// //     if (cmd.is_find_enemy == 0)
// //     {
// //         g_robot_status.aimbot_state = static_cast<uint8_t>(Aimbot_State_e::AIM_LOST_TARGET);
// //     }
// //
// //     if (cmd.is_find_enemy == 1)
// //     {
// //         g_robot_status.aimbot_state = static_cast<uint8_t>(Aimbot_State_e::AIM_FIND_TARGET);
// //     }
// //
// //     if (cmd.distance_status == 0 && cmd.is_find_enemy == 1)
// //     {
// //         g_robot_status.aimbot_state = static_cast<uint8_t>(Aimbot_State_e::AIM_READY_TO_FIRE);
// //     }
// //
// //     if (cmd.aim_online_state == 0)
// //     {
// //         g_robot_status.aimbot_state = static_cast<uint8_t>(Aimbot_State_e::AIM_OFFLINE);
// //     }
// // }
//
// void OmniWheelChassis::TransmitChassisData()
// {
//     /************************弹速一直在波动，专门处理一下，相当于滤波了********************************/
//
//     // static uint16_t shooter_17mm_barrel_heat_last = 0;
//     // float current_speed = g_referee_core.GetShootData().initial_speed;
//     // uint16_t shooter_17mm_barrel_heat = g_referee_core.GetPowerHeatData().shooter_17mm_1_barrel_heat;
//     //
//     // // 1. 判断是否真的发射了
//     // if (shooter_17mm_barrel_heat_last != shooter_17mm_barrel_heat)
//     // {
//     //     // 如果裁判系统偶尔抽风发来 0 速度，可以过滤掉
//     //     if (current_speed > 15.0f)
//     //     {
//     //         // 2. 先判断队列是否已经满了，满了就先弹出最老的那个
//     //         // 注意：这里是 >=
//     //         if (Bullet_Speed_Queue.Get_Length() >= MAX_Bullet_Speed_Queue_Size)
//     //         {
//     //             Bullet_Speed_Queue_Sum -= Bullet_Speed_Queue.Get_Front();
//     //             Bullet_Speed_Queue.Pop();
//     //         }
//     //
//     //         // 3. 再将新数据压入队列，并累加
//     //         Bullet_Speed_Queue_Sum += current_speed;
//     //         Bullet_Speed_Queue.Push(current_speed);
//     //     }
//     //
//     //     // 4. 更新“上一次”的热量记录
//     //     shooter_17mm_barrel_heat_last = shooter_17mm_barrel_heat;
//     // }
//     //
//     // // 5. 计算并输出平均值 (放在判断外面，保证即使不开枪，也能输出上一段时间的平均值)
//     // if (Bullet_Speed_Queue.Get_Length() > 0)
//     // {
//     //     Bullet_Speed_Average = Bullet_Speed_Queue_Sum / Bullet_Speed_Queue.Get_Length();
//     //     feedback.bullet_speed = static_cast<uint16_t>(Bullet_Speed_Average * 1024);
//     // }
//     // /**********************弹速处理结束**************************/
//
//     // 填充反馈数据并上传
//     feedback.rec_vx = static_cast<int16_t>(data.real_vx * 1000);
//     feedback.rec_vy = static_cast<int16_t>(data.real_vy * 1000);
//     feedback.rec_omega = data.real_omega;
//     // feedback.reference_online_state = g_referee_core.IsOnline();
//     // feedback.rest_heat = g_referee_core.GetPowerHeatData().shooter_17mm_1_barrel_heat;
//     // feedback.shooter_barrel_cooling_value = g_referee_core.GetGameRobotState().shooter_barrel_cooling_value;
//     // feedback.robot_level = g_referee_core.GetGameRobotState().robot_level;
//     // feedback.shooter_heat_limit = g_referee_core.GetGameRobotState().shooter_barrel_heat_limit;
//     // feedback.robot_color = g_referee_core.GetGameRobotState().robot_id > 7 ? 0 : 1;// 我方颜色id小于7是红色,大于7是蓝色, 0:blue , 1:red
//
// #ifdef ONE_BOARD
//     PubPushMessage(chassis_pub, (void *)&feedback);
// #endif
//
// #ifdef CHASSIS_BOARD
//     static uint32_t cnt = 0;
//     if (cnt++ % 5 == 0)
//         can_comm.Send(feedback);
// #endif
// }
//
// // void OmniWheelChassis::UpdataCapData()
// // {
// //
// //     cap.SetActiveChargingLimit(0.9f); // 设置充电上限为90%
// //     cap.SetRefereePowerLimit(static_cast<uint16_t> (power_max_limit));
// //     cap.SetRefereeEnergyBuffer(g_referee_core.GetPowerHeatData().buffer_energy);
// //     cap.Send();
// // }
//
//
//
// void OmniWheelChassis::ChassisMotionPlan() {
//     if (cmd.chassis_mode == CHASSIS_ZERO_FORCE)
//     {
//         chassis_vx = 0.0f;
//         chassis_vy = 0.0f;
//         chassis_omega = 0.0f;
//         return;
//     }
//
//     // 遥控器速度以云台正方向为 x 轴，旋转到当前底盘坐标系后再做轮速解算。
//     const float gimbal_vx = cmd.vx / 1000.0f;
//     const float gimbal_vy = cmd.vy / 1000.0f;
//     const float cos_yaw = std::cos(Yaw_Offset);
//     const float sin_yaw = std::sin(Yaw_Offset);
//     chassis_vx = gimbal_vx * cos_yaw - gimbal_vy * sin_yaw;
//     chassis_vy = gimbal_vx * sin_yaw + gimbal_vy * cos_yaw;
//
//     /**
//      * @brief 底盘角速度规划
//      * @details
//      * 根据底盘模式计算角速度指令：
//      * - CHASSIS_FOLLOW_GIMBAL_YAW：对底盘-云台偏角做闭环跟随。
//      * - CHASSIS_ROTATE：仅在平移速度为零时执行原地自旋。
//      * - CHASSIS_NO_FOLLOW：直接使用上层下发的角速度。
//      */
//     switch (cmd.chassis_mode)
//     {
//         case CHASSIS_FOLLOW_GIMBAL_YAW:
//         {
//             if (cmd.gimbal_mode != GIMBAL_TIGHTEN)
//             {
//                 /**
//                 * @brief 云台跟随角速度解算
//                 * @details
//                 * 先将偏角约束到 [-PI, PI]，再输入 follow_pid，
//                 * 由 PID 输出底盘角速度（符号与系统定义保持一致）。
//                 */
//
//                 if (std::isnan(Yaw_Offset))
//                 {
//                     Yaw_Offset = 0;
//                 }
//                 float error = Yaw_Offset;
//
//                 error = Math_Modulus_Normalization(error, 2 * PI); // 将误差约束到 [-PI, PI]
//
//                 follow_pid.Set_Target(0.0f);
//                 follow_pid.Set_Measure(error);
//                 chassis_omega = -follow_pid.calculate();
//             }
//             else
//             {
//                 chassis_omega = cmd.wz / 100.0f; // 如果云台处于缩进模式，直接使用上层角速度指令（换算为 rad/s）
//             }
//             break;
//         }
//         case CHASSIS_ROTATE:
//             /** @brief 自旋模式：静止时给定固定角速度 */
//             chassis_omega = 10.0f;
//             break;
//         case CHASSIS_NO_FOLLOW:
//             /** @brief 不跟随模式：直接使用上层角速度指令（换算为 rad/s） */
//             chassis_omega = cmd.wz / 100.0f;
//             break;
//         default:
//             break;
//     }
// }
//     //
//     // /**
//     //  * @brief 平移速度斜坡规划（云台坐标系）
//     //  * @details
//     //  * 1. 上层输入速度 cmd.vx/cmd.vy 由 mm/s 转为 m/s，作为云台坐标系目标速度。
//     //  * 2. 将当前底盘真实速度 data.real_vx/data.real_vy 从底盘坐标系旋转到云台坐标系，
//     //  *    作为斜坡算法的真实值输入。
//     //  * 3. 在云台坐标系下对 X/Y 分别执行斜坡规划。
//     //  * 4. 将斜坡输出再旋回到底盘坐标系，得到最终底盘目标速度 chassis_vx/chassis_vy。
//     //  */
//     // float yaw_rad = Yaw_Offset; // 云台相对于底盘的偏角，单位为弧度
//     //
//     // /*******************单独调试用**************************/
//     // // yaw_rad = 0;
//     // // cmd.vx = dt7_remote.GetData().rc.rocker_l1 * 3000.0f;
//     // // cmd.vy = dt7_remote.GetData().rc.rocker_l_ * 3000.0f;
//     // /*******************单独调试用**************************/
//     //
//     // float cos_yaw = arm_cos_f32(yaw_rad);
//     // float sin_yaw = arm_sin_f32(yaw_rad);
//
//     // /** @brief 云台坐标系下的目标平移速度（m/s） */
//     // float expect_direction_velocity_x = cmd.vx / 1000.0f;
//     // float expect_direction_velocity_y = cmd.vy / 1000.0f;
//     //
//     // target_vx = expect_direction_velocity_x;
//     // target_vy = expect_direction_velocity_y;
//     // offset_angle = Yaw_Offset * Rad_to_angle;
//     //
//     // /**
//     //  * @brief 将当前底盘速度投影到云台坐标系
//     //  * @note 等价于乘以旋转矩阵 R(-yaw)。
//     //  */
//     // float chassis_now_direction_vx = data.real_vx * cos_yaw + data.real_vy * sin_yaw;
//     // float chassis_now_direction_vy = -data.real_vx * sin_yaw + data.real_vy * cos_yaw;
//
//     // /** @brief 斜坡输入：真实速度 + 目标速度 */
//     // Slope_Speed_X.Set_Now_Real(chassis_now_direction_vx);
//     // Slope_Speed_Y.Set_Now_Real(chassis_now_direction_vy);
//     // Slope_Speed_X.Set_Target(expect_direction_velocity_x);
//     // Slope_Speed_Y.Set_Target(expect_direction_velocity_y);
//     // Slope_Omega.Set_Now_Real(data.real_omega);
//     // Slope_Omega.Set_Target(chassis_omega);
//     //
//     // /** @brief 斜坡计算（Class_Slope 当前接口为 Calculate） */
//     // Slope_Speed_X.Calculate();
//     // Slope_Speed_Y.Calculate();
//     // Slope_Omega.Calculate();
//     //
//     // /** @brief 云台坐标系下的斜坡输出 */
//     // float planning_direction_vx = Slope_Speed_X.Get_Out();
//     // float planning_direction_vy = Slope_Speed_Y.Get_Out();
//     // float planning_direction_omega = Slope_Omega.Get_Out();
//
//     // 云台相对于底盘角度加前馈三角函数
//     // float cos_yaw_feedforward, sin_yaw_feedforward;
//     // cos_yaw_feedforward = arm_cos_f32(yaw_rad - data.real_omega * Chassis_Omega_Feedforward);
//     // sin_yaw_feedforward = arm_sin_f32(yaw_rad - data.real_omega * Chassis_Omega_Feedforward);
//     //
//     // /** @brief 旋回到底盘坐标系，供后续运动学解算使用 */
//     // chassis_vx = planning_direction_vx * cos_yaw_feedforward - planning_direction_vy * sin_yaw_feedforward;
//     // chassis_vy = planning_direction_vx * sin_yaw_feedforward + planning_direction_vy * cos_yaw_feedforward;
//     // chassis_omega = planning_direction_omega;
// // }
