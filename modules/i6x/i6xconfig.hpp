//
// Created by LENOVO on 2026/11/26.
//

#ifndef SENTRY_YT2026_I6XCONFIG_HPP
#define SENTRY_YT2026_I6XCONFIG_HPP

#include <array>
#include <cstdint>
#include "Daemon.h"
#include "bsp_usart.h"

extern "C"
{
#include "usart.h"
}

/**
 * @brief FSi6x 配置和数据结构.
 *
 * 这里只放 FSi6x 模块自身需要的硬件绑定, S.BUS 协议常量和数据快照类型.
 * 串口注册, daemon 构造和 S.BUS 解包流程在 FSi6X 类中完成.
 */
namespace FSi6XConfig
{
	/**
	 * @brief FSi6x 使用的串口句柄.
	 */
	static constexpr auto FSI6X_USART_HANDLE = &huart5;

	/**
	 * @brief FSi6x 默认 daemon 超时计数.
	 *
	 * 实际超时时间 = daemonTask 调用周期 * FSI6X_DAEMON_TIMEOUT.
	 */
	// DaemonTask 每约 10 ms 检查一次。
	static constexpr uint16_t FSI6X_DAEMON_TIMEOUT = 10U;

	// 额外使用实际接收时间判断，单位 ms。
	static constexpr uint32_t FSI6X_RECEIVE_TIMEOUT_MS = 100U;

	/**
	 * @brief FSi6x 使用的 S.BUS 协议常量.
	 */
	struct SBUSProtocol
	{
		static constexpr uint8_t FRAME_LEN		 = 25U;	  ///< S.BUS 固定接收帧长.
		static constexpr uint8_t FRAME_HEAD		 = 0x0FU; ///< S.BUS 帧头标志.
		static constexpr uint8_t FRAME_END		 = 0x00U; ///< S.BUS 帧尾标志.
		static constexpr uint8_t FLAG_FRAME_LOST = 0x04U; ///< S.BUS 丢帧标志.
		static constexpr uint8_t FLAG_FAIL_SAFE	 = 0x08U; ///< S.BUS 失控保护标志.

		static constexpr uint8_t CHANNEL_NUM	 = 10U;	  ///< 当前解包的原始通道数量.
		static constexpr uint16_t CHANNEL_MIN	 = 172U;  ///< S.BUS 通道原始值下限.
		static constexpr uint16_t CHANNEL_CENTER = 1024U; ///< S.BUS 通道中心值.
		static constexpr uint16_t CHANNEL_MAX	 = 1811U; ///< S.BUS 通道原始值上限.
	};

	enum Channel : uint8_t
	{
		RIGHT_X,
		RIGHT_Y,
		LEFT_Y,
		LEFT_X,
		VRA,
		VRB,
		ANALOG_CHANNEL_NUM,
	};

	enum Switch : uint8_t
	{
		SWA,
		SWB,
		SWC,
		SWD,
		SWITCH_NUM,
	};

	enum SwitchPosition : uint8_t
	{
		SWITCH_LOW,
		SWITCH_MID,
		 SWITCH_HIGH,
	};

	/**
	 * @brief FSi6x 构造配置.
	 */
	struct Config
	{
		UART_HandleTypeDef *uart_instance{}; ///< 绑定到 FSi6x 接收机的串口句柄.
		uint16_t daemon_count{};				 ///< 与 DaemonInstance::Init 的计数类型一致.
	};

	/**
	 * @brief FSi6x 实例的持久属性.
	 */
	struct Attribute
	{
		UART_HandleTypeDef *uart_instance{}; ///< 绑定到 FSi6x 接收机的串口句柄.
		uint16_t daemon_count{};				 ///< 与 DaemonInstance::Init 的计数类型一致.
	};

	/**
	 * @brief 提供给上层任务使用的 FSi6x 数据快照.
	 *
	 * channel[0] 至 channel[3] 分别对应右摇杆 X/Y 和左摇杆 Y/X.
	 * channel[4] 和 channel[5] 分别对应 VRA 和 VRB.
	 * switch_position[0] 至 switch_position[3] 分别对应 SWA 至 SWD.
	 */
	struct Output
	{
		std::array<int16_t, ANALOG_CHANNEL_NUM> channel{}; ///< 已减去中心偏移的模拟通道值.
		std::array<uint8_t, SWITCH_NUM> switch_position{}; ///< 拨杆档位值.
		bool is_online{};								   ///< 本次快照对应的链路在线状态.
	};

	/**
	 * @brief FSi6x 运行时依赖和中断侧状态.
	 */
	struct Dependency
	{
		// 默认无有效输入，收到完整有效帧后才允许运行。
		volatile bool frame_valid = false;
		volatile uint32_t last_valid_tick = 0U;

		USARTInstance *usart_instance{}; ///< BSP 串口实例，不是 HAL 串口句柄.

		std::array<int16_t, ANALOG_CHANNEL_NUM> receive_channel{}; ///< ISR 解析后的模拟通道缓存.
		std::array<uint8_t, SWITCH_NUM> receive_switch_position{}; ///< ISR 解析后的拨杆缓存.

		DaemonInstance fsi6x_daemon{}; ///< Init 后才注册到工程 daemon 管理器.
	};
} // namespace FSi6XConfig

#endif //SENTRY_YT2026_I6XCONFIG_HPP
