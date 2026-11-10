# 云台姿态双板通信

`robot_angle::Instance()` 的构造函数按底盘 chassis 的注册方式创建
`CanComm<Gimbal_Angle_Data_s, Chassis_Upload_Data_s>`。首次调用必须在
FDCAN 外设和 DWT 初始化后；当前由 `INS_Task` 在 IMU 初始化完成后调用。

- 总线：FDCAN1，经典 CAN，1 Mbps。
- 云台发送/底盘接收：标准 ID `0x115`，载荷仅 yaw/pitch。
- 底盘发送/云台接收：标准 ID `0x114`，沿用原底盘上传数据。
- IMU 解算：1 kHz；云台姿态上传：每 5 ms 一次，200 Hz。
- `DaemonTask` 周期为 10 ms，`daemon_reload = 10` 表示 100 ms。

两个工程的 `robot_angle_protocol.h` 必须保持一致。姿态载荷采用
小端 IEEE 754 float32，只包含 yaw 和 pitch 两个角度，共 8 字节。

| 字节偏移 | 字段 | 单位 |
| --- | --- | --- |
| 0 | yaw | deg，[-180, 180] |
| 4 | pitch | deg |

调用现有 `canx_send_data()`，通过 `0x115` 直接发送 yaw/pitch 共 8 字节、一个 CAN 帧。
姿态方向不添加 CanComm 封装。欧拉角表示 IMU 启动参考系中的云台姿态；
计算云台相对底盘角度还需要底盘航向、轴向和零位标定。跨越
±180 度时，两端分别计圈，再用连续 yaw 求差；底盘跟随只将最终相对角映射到 ±180 度。

云台任务已接入：

```cpp
ins_sys.update();
attitude = ins_sys.getAttitude();
robot_angle::Instance().Update(attitude);
```

只有 attitude.valid 为真、yaw/pitch 为有限值且采样未超过 100 ms 时才发送；SPI/硬件 ID/DRDY 无效或数据过期时不上传旧姿态。底盘依靠接收超时停用旧角度。
底盘 `Update()` 会缓存接收姿态，不将其作为运动命令：

```cpp
auto& chassis = OmniWheelChassis::Instance();
if (chassis.IsGimbalAngleOnline()) {
    const auto& angle = chassis.GetGimbalAngle();
    const float gimbal_yaw_deg = angle.yaw;
    // 如控制层需要弧度：gimbal_yaw_deg * 0.01745329252f。
}
```

读取接口在底盘控制任务中使用。未收到有效姿态或超过 100 ms 后，
`IsGimbalAngleOnline()` 返回 false，缓存仍保留最后一次有效值。
云台端可通过 `GetChassisFeedback()` 与 `IsChassisOnline()` 读取反向反馈。

编译验证覆盖两个 STM32 工程。主机测试使用实际 CanComm 与 CRC8 代码、
模拟 CAN 驱动，验证分包往返、CRC 拒收、5 ms 限频、NaN 拒收、反向反馈、
反馈超时、中断状态保持和 HAL tick 回绕。上板后需检查两端共地、CAN_H/L
与终端电阻，并观察发送周期、姿态数值和拔线后的在线状态。

## 本次启动流程修正

BMI088 初始化与校准有超时限制；失败时不发布姿态，其他 RTOS 任务继续运行。
先等待 50±1℃ 稳定，再采集有效静止样本进行零偏校准。运动或无效采样会重新计数，
加热电压及过温检查仍保留，校准失败后修复原因并复位重试。

## 正前方对齐

人工对齐云台和底盘正前方并静止，在底盘调试器置 `robot_yaw_align_request=1`，
等 `robot_yaw_align_result=1` 后再恢复遥控。标定保存在 RAM，本板不修改 IMU yaw
启动参考系、不改变 yaw 姿态载荷。陀螺仪零偏校准不能代替机械正前方对齐。
