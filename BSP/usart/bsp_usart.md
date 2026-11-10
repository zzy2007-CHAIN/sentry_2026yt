# bsp_usart (C++ Refactored)

`bsp_usart` 是针对 **STM32 HAL 库** 开发的串口板级支持层。经过 C++ 重构，该模块实现了高度封装的串口对象管理、非阻塞的发送队列以及**双缓冲（Ping-Pong）接收机制**，旨在解决高频调用导致的丢包问题。

---

## 核心特性
- **发送队列 (Tx FIFO)**  
  内置环形缓冲区。短时间内连续调用发送函数时，数据会自动进入队列，由底层通过 TX_Complete 中断链式发送，彻底解决 `HAL_BUSY` 导致的丢包。
- **双缓冲接收 (Rx Ping-Pong)**  
  底层维护两个接收缓冲区。当一包数据接收完成并触发回调时，DMA 会立即切换到另一个缓冲区继续接收，确保在应用层解析数据期间不会丢失新到达的字节。
- **多模式支持**  
  支持 Blocking (阻塞)、IT (中断) 和 DMA 三种传输模式。
- **C++ 封装**  
  通过静态分发技术桥接 HAL 库的 C 风格回调，每个串口实例为一个独立的 `UsartInstance` 对象。
- **原子性发送保障**  
  `USARTSend()` 函数保证发送操作的**原子性**，内部处理逻辑如下：
  - **完整性检查**：数据拷贝前，系统会检查 Tx FIFO 剩余空间。若空间不足，放弃本次发送并返回 `false`。
  - **防止数据碎片**：确保进入硬件发送流的数据始终是**完整帧**，不会因缓冲区满导致一帧数据被截断（半包问题）。
  - **返回值建议**：开发者应检查 `Send()` 返回值。若返回 `false`，表示发送频率过高导致队列溢出，建议提升波特率或扩大 `kTxBuffLimit`。
-  **数据粘合 (Data Bundling)**  
  为了最大化总线效率，底层驱动在发送时会进行“数据粘合”：如果发送队列中存在多帧排队数据，底层会尝试将它们合并为一次连续的 DMA 传输。这对于小包高频发送的场景能有效减少中断次数和硬件开销。

---

## 使用说明
### 1. 注册串口实例
若你需要为一个新模块（如视觉通信、遥控器解析）启用串口，首先需要定义一个回调函数，然后配置并注册实例。

```cpp
// 1. 定义接收回调函数
void Vision_Callback(UsartInstance* instance) {
    // 获取刚刚接收完成的数据缓冲区指针
    uint8_t* rx_data = instance->GetRxBuffer();
    // 进行协议解析...
    // 注意：回调结束后，该缓冲区会被bsp层自动清空
}

// 2. 配置并注册
void Init() {
    UsartInstance::Config config;
    config.uart_handle = &huart1;      // 指定硬件串口句柄
    config.rx_size = 32;               // 设定单包数据长度
    config.callback = Vision_Callback; // 设定回调函数

    // 注册并获取实例指针
    UsartInstance* vision_uart = UsartInstance::Register(config);
}
```

### 2. 发送数据
调用实例对象的 `Send()` 方法。你可以连续多次调用，数据会按顺序排队发送。

```cpp
uint8_t msg[] = "Hello World";
// 默认使用 DMA 异步发送（推荐）
vision_uart->Send(msg, sizeof(msg), UsartTransmitMode::DMA);

// 如果是关键性调试信息，也可以选择阻塞模式
vision_uart->Send(msg, sizeof(msg), UsartTransmitMode::Blocking);
```

### 3. 状态检查
虽然有了发送队列，但在某些对实时性要求极高的场景下，你可能需要检查队列是否已满或串口是否完全闲置：

```cpp
if (vision_uart->IsReady()) {
    // 此时发送队列为空且硬件处于 READY 状态
}
```

---

## 代码结构与类型定义
### 关键常量
- `kRxBuffLimit (256)`: 单次接收最大长度上限。
- `kTxBuffLimit (512)`: 发送环形队列的大小。若单次突发发送量极大，请调大此值。
- `kMaxInstanceCount (8)`: 系统支持的最大串口实例数量。

### 传输模式枚举
```cpp
enum class UsartTransmitMode {
    None = 0,
    Blocking, // 阻塞模式：函数直到发送完才返回
    IT,       // 中断模式：异步发送，利用发送队列
    DMA       // DMA模式：异步发送，利用发送队列（性能最优）
};
```

### 成员变量说明
`UsartInstance` 类内部自动管理以下资源：
- `recv_buffer_0/1`：双接收缓冲区，实现切换。
- `tx_fifo_`：发送环形缓冲区，容量由 `kTxBuffLimit` 决定。
- `tx_active_buffer_`：DMA 专用连续内存缓冲区，用于解决环形缓冲区跨越边界时的地址连续性问题。

---

## 内部原理简述
### 接收流程
1. 调用 `Register` 时，底层通过 `HAL_UARTEx_ReceiveToIdle_DMA` 开启监听。
2. 硬件触发 `RxEvent`（空闲中断或满中断）时，进入静态分发器 `DispatchRxEvent`。
3. 自动切换 `rx_buffer_active` 指针，重新启动下一次 DMA 接收，随后才调用用户回调。

### 发送流程
1. `Send()` 被调用时，数据被拷贝进 `tx_fifo_`。
2. 若当前 `is_sending_` 为 `false`，则触发 `TryNextTransmit()`。
3. `TryNextTransmit()` 从 FIFO 提取数据至 `tx_active_buffer_` 并启动硬件传输。
4. 硬件传输完成后，触发 `HAL_UART_TxCpltCallback`，再次调用 `TryNextTransmit()` 处理队列中剩余数据。

---

## 注意事项
- **内存段**：实例数组被放置在 `.AXI_SRAM` 段，以确保 D1 域的 DMA 可以直接访问。如果在其他系列芯片上使用，请确保缓冲区地址对 DMA 可见。
- **缓冲区溢出**：若发送频率远高于波特率物理上限，`tx_fifo_` 最终会溢出。目前策略是丢弃新数据，建议根据波特率合理设置 `kTxBuffLimit`。
- **线程安全**：`Send()` 函数内部使用了 `__disable_irq()` 进行临界区保护，确保在多优先级中断环境下队列索引不会损坏。