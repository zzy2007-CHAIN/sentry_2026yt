//
// Created by LENOVO on 2026/10/12.
//
#include "task.h"
#include "DJI.h"
#include "bsp_dwt.h"
#include "Daemon.h"
#include "spi.h"
#include "usb_device.h"
#include "cmsis_os.h"
#include "bsp_pwm.h"
#include "usart.h"
#include "INS_Task.h"
#include "BMI088.h"
#include "DR16.h"
#include "robot_comm.h"
#include "robot_angle.h"
#include "USB_GPS.h"
#include "Dyaw.h"
#include "robot_cmd.h"
#include "Dyaw.h"

extern "C" osMutexId robotControlMutexHandle;

modules::InertialSystem::Attitude attitude = {0};
volatile HAL_StatusTypeDef adc_init_status = HAL_ERROR; // 调试器查看 ADC 启动结果
volatile HAL_StatusTypeDef imu_init_status = HAL_BUSY; // 非 HAL_OK 时禁止发布姿态

void RobotInit() {
    USB_GPS_Init();
    // 初始化USB设备
    MX_USB_DEVICE_Init();
    __disable_irq();
    // 初始化DWT, 480MHz
    DWT_Init(480);
    // 初始化PWM,用于陀螺仪温控
    BSP_PWM_Init();
    // 配置电源输出（保持原来默认关闭的输出状态）
    BSP_Power.Init();
    DR16_Init(&huart5); // 遥控器的串口
    // 电源的ADC
    ADC_Init(&hadc1, ADC_BUFFER_SIZE); // 128 点 = 64 组 PC4/PA5，ISR 内分通道平均

}


/****************************************** FreeRTOS任务 **********************************************/

#ifdef __cplusplus
        extern "C"
{
#endif

    // void RobotTask(void const *argument)
    // {
    //     osDelay(1000);
    //
    //     auto& yaw = Dyaw::Instance();
    //     auto& comm = robot_comm::Instance();
    //
    //     yaw.InitRobotControl();
    //
    //     uint32_t task_tick = osKernelSysTick();
    //
    //     for (;;)
    //     {
    //         comm.Update();    // 更新姿态、遥控目标、底盘反馈
    //         yaw.RunControl(); // 更新云台控制状态并输出力矩
    //         comm.Send();      // 使用更新后的状态发送底盘命令
    //
    //         osDelayUntil(&task_tick, 1);
    //     }
    // }

    void RobotTask(void const *argument)
    {
        osDelay(1000);

        auto& yaw = Dyaw::Instance();
        osMutexWait(robotControlMutexHandle, osWaitForever);
        yaw.InitRobotControl(); // 上电只使能一次，与通信任务互斥。
        osMutexRelease(robotControlMutexHandle);

        uint32_t task_tick = osKernelSysTick();
        for (;;)
        {
            osMutexWait(robotControlMutexHandle, osWaitForever);
            yaw.RunControl(); // 只更新云台闭环并发送电机力矩。
            osMutexRelease(robotControlMutexHandle);
            osDelayUntil(&task_tick, 1);
        }
    }

void DaemonTask(void const * argument)
{
    for (;;)
    {
        DaemonManagerTask();
        osDelay(10);
    }
}

void CoomTask(void const *argument)
{
    auto& comm = robot_comm::Instance();

    uint32_t task_tick = osKernelSysTick();

    for (;;)
    {
        osMutexWait(robotControlMutexHandle, osWaitForever);
        // 电机初始化完成后才更新通信，判断与更新放在同一把锁内。

            comm.Update(); // 姿态、遥控目标、底盘反馈。
            comm.Send();   // 与电机发送互斥，底盘命令内部5ms限频。

        osMutexRelease(robotControlMutexHandle);

        osDelayUntil(&task_tick, 1);
    }
}

// void MotorControlTask(void const * argument)
// {
//     for (;;)
//     {
//         Motor::DMMotorManager::Instance().ControlAll();
//         Motor::DMMotorManager::Instance().TransmitAll();
//         Motor::DJIMotorManager::Instance().ControlAll();
//         Motor::DJIMotorManager::Instance().TransmitAll();
//         osDelay(1);
//     }
// }


// void USBTask(void const * argument)
// {
//     for (;;)
//     {
//         USB_GPS_Task(); // 在实际启用的机器人任务中解析上位机控制帧
//         osDelay(1);
//     }
// }

// 本板 BMI088 独立解算姿态，发布给 Dyaw 的角度闭环。
void INS_Task(void const * argument)
{
    __attribute__((section(".AXI_SRAM"))) static modules::InertialSystem ins_sys(
    { &hspi2, CS2_ACCEL_GPIO_Port, CS2_ACCEL_Pin, CS2_GYRO_GPIO_Port, CS2_GYRO_Pin },
     sensors::BMI088::EnableCalib | sensors::BMI088::EnableTempCtrl); // 位标志用 | 同时启用，不能用 &

    /// 1. 初始化 (包含传感器配置、校准和 PID 设置)
    imu_init_status = ins_sys.init();
    uint32_t task_tick = osKernelSysTick();

    for(;;)
    {
        // 1. 系统更新 (1000Hz)
        ins_sys.update();
        attitude = ins_sys.getAttitude(); // 发布 yaw_rad、有效标志和采样时间；不再发送裸姿态帧。
        // 2. 绝对延时，保证频率稳定
        osDelayUntil(&task_tick, 1);

    }
}



/**
 * @brief 该任务用于处理一些通用的功能,如状态监测/故障检测/系统保护等,可以根据需要添加更多的功能
 * @note 该任务的优先级应该设置为最低,以确保其他任务的实时性,同时也可以通过调整osDelay()的时间来控制该任务的运行频率,避免占用过多的CPU资源
 */
void GeneralTask(void const * argument)
{
    /* USER CODE BEGIN GeneralTask */
    static uint32_t cnt = 0;
    /* Infinite loop */
    for(;;)
    {
        if (cnt % 100 == 0)
        {
            DWT_SysTimeUpdate(); // 更新 DWT 的系统时间，确保其计时准确
        }

        cnt++;
        osDelay(1);
    }
    /* USER CODE END GeneralTask */
}

#ifdef __cplusplus
}
#endif



/************************************** 定时器中断回调任务 *******************************************/


/**
 * @brief 每125us调用一次
 *
 */
void Task125us_Callback()
{

}
/**
 * @brief 每10us调用一次
 *
 */
void Task10us_Callback()
{

}
