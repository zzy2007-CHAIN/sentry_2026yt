# FDCAN 驱动模块使用指南 (BSP_CAN)

## 1. 模块简介

bsp_can 模块旨在简化 STM32 (特别是 H7 系列) FDCAN 的配置和使用。

- 
- **单例管理**：使用 FdcanManager 统一管理所有物理总线（FDCAN1, 2, 3）。
- **多实例分发**：支持多个设备（电机、传感器）注册，根据 rx_id 自动将接收到的报文分发给对应的解析回调函数。
- **兼容性**：支持经典 CAN (Classic CAN) 和 CAN FD 模式。
- **自动初始化**：在第一个设备注册时自动开启物理总线并配置过滤器。

------



## 2. 核心架构

1. **FdcanConfig**：结构体，用于定义一个 CAN 设备的 ID、总线句柄、回调函数等初始化信息。
2. **FdcanInstance**：代表一个具体的 CAN 设备。包含发送/接收缓冲区和 Transmit 方法。
3. **FdcanManager**：全局唯一的管理者。负责注册实例、配置过滤器、在中断中分发数据。

------



## 3. 使用步骤

### 第一步：定义回调函数

回调函数用于解析接收到的数据。通常在对应模块（如电机驱动类）中定义。

codeC++



```
// 示例：解析某电机的反馈数据
void Motor_Callback(bsp::FdcanInstance* instance) {
    // 此时 instance->rx_buff 中已填充了最新的 8 字节数据
    // instance->id 可以强制转换为你的对象指针 (owner_id)
    uint16_t angle = (instance->rx_buff[0] << 8) | instance->rx_buff[1];
    int16_t speed = (instance->rx_buff[2] << 8) | instance->rx_buff[3];
    // ... 具体的解析逻辑
}
```

### 第二步：配置并注册实例

在初始化代码（或构造函数）中，填充 FdcanConfig 并通过 FdcanManager 注册。

codeC++



```
#include "bsp_can.h"

// 1. 外部引用 HAL 库句柄 (由 CubeMX 生成)
extern FDCAN_HandleTypeDef hfdcan1;

void My_Module_Init() {
    bsp::FdcanConfig config;
    
    config.can_handle = &hfdcan1;          // 绑定总线
    config.mode = bsp::FdcanMode::Classic_mod; // 经典模式
    config.tx_id = 0x200;                  // 发送 ID
    config.rx_id = 0x201;                  // 接收 ID
    config.callback = Motor_Callback;      // 绑定回调
    config.owner_id = nullptr;             // 可选：指向拥有者对象

    // 2. 注册并获取实例指针
    bsp::FdcanInstance* motor_can = bsp::FdcanManager::Instance().Register(config);
}
```

### 第三步：发送数据

通过注册返回的 FdcanInstance 指针调用 Transmit 方法。

codeC++



```
void Send_Control_Command(bsp::FdcanInstance* ins, int16_t current) {
    // 1. 填充发送缓冲区
    ins->tx_buff[0] = (current >> 8) & 0xFF;
    ins->tx_buff[1] = current & 0xFF;
    
    // 2. 设置数据长度 (默认已配置为 8)
    ins->SetDLC(8);
    
    // 3. 发送数据 (超时时间 1ms)
    ins->Transmit(1.0f);
}
```

------



## 4. 关键 API 说明

### FdcanManager (全局管理)

| 方法                | 说明                                                       |
| ------------------- | ---------------------------------------------------------- |
| Instance()          | 获取单例对象的引用。                                       |
| Register(config)    | 传入配置，返回一个已激活的 FdcanInstance 指针。            |
| DaemonCallback(...) | **内部使用**，在中断回调中被调用，执行软件 ID 过滤和分发。 |

### FdcanInstance (设备实例)

| 成员/方法         | 说明                                |
| ----------------- | ----------------------------------- |
| Transmit(timeout) | 将 tx_buff 中的内容发出。           |
| SetDLC(length)    | 修改单次发送的数据长度 (1-8 字节)。 |
| SetID(id)         | 动态修改发送报文的 ID。             |
| tx_buff[8]        | 发送缓冲区。                        |
| rx_buff[8]        | 接收缓冲区（中断自动填充）。        |
| rx_len            | 最近一次接收到的数据长度。          |

------



## 5. 注意事项

1. 
2. **硬件准备**：必须确保 hfdcan1/2/3 已由 STM32CubeMX 生成并正确初始化。物理总线的波特率、时序在 CubeMX 中设置。
3. **过滤器逻辑**：本模块默认配置总线过滤器为**“全通”**（ID=0, Mask=0），所有报文都会进入 FIFO。软件层面通过 DaemonCallback 中的 for 循环匹配 rx_id 进行分发。**优势**：配置极其简单，不占用硬件过滤器位。**注意**：如果总线负载极高且包含大量无关报文，可能会略微增加 CPU 中断负担。
4. **内存分配**：FdcanManager 实例被放置在 .AXI_SRAM（对于 H7 建议使用），以获得更高的访问性能。
5. **ID 冲突**：注册时，同一条总线上不允许出现重复的 rx_id，否则会触发 while(1) 断言。

------



## 6. 进阶：动态修改 ID

如果你的设备（如某些超声波雷达）需要切换发送 ID：

codeC++



```
my_instance->SetID(0x301);
my_instance->Transmit(1.0f);
my_instance->SetID(0x302);
my_instance->Transmit(1.0f);
```

------



## 7. 补充：C 接口兼容

如果你在某些旧的 C 文件中需要发送数据，可以使用模块提供的工具函数：

codeC



```
// 仅发送，不涉及复杂的实例管理
canx_send_data(&hfdcan1, 0x123, data_ptr, 8);
```

------



> **Tip**: 使用 Typora 时，可以利用 Ctrl + Shift + L 快速显示大纲，方便在各个章节间跳转。