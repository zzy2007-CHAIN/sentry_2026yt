//
// Created by LENOVO on 2026/11/26.
//
#ifndef SENTRY_YT2026_I6X_HPP
#define SENTRY_YT2026_I6X_HPP

#include <array>
#include "Daemon.h"
#include "i6xconfig.hpp"

/**
 * @brief FSi6x S.BUS 遥控接收模块.
 *
 * 数据流:
 * USART RX callback -> Dependency 接收缓存 -> Receive() -> Output.
 *
 * @note isOnline() 只表示最近是否收到合法 S.BUS 帧, 不表示遥控输入处于安全状态.
 * @note 当前仅完成工程接口适配，尚未调用 getInstance()，也未接入控制链路.
 *       本文件仍解析 S.BUS；用户提供的 32 字节协议尚未在此实现.
 */
class FSi6X
{
	/*----------------------------------------持久对象----------------------------------------*/
	struct Instance
	{
		FSi6XConfig::Attribute attribute{};	  ///< 构造配置的持久属性.
		FSi6XConfig::Dependency dependency{}; ///< BSP 依赖和运行状态.
		FSi6XConfig::Output output{};		  ///< 上层读取的遥控器数据.
	};

	Instance _instance{};

	// 工程 BSP 使用无参回调；仅记录已构造的单例，回调内不触发单例初始化。
	static FSi6X *&_callbackOwner()
	{
		static FSi6X *owner = nullptr;
		return owner;
	}

	/*----------------------------------------私有方法----------------------------------------*/
	/**
	 * @brief 解包指定 S.BUS 原始通道.
	 *
	 * @param frame 已通过帧长校验的完整 S.BUS 帧.
	 * @param channel 原始通道编号.
	 * @return 通道的 11 bit 原始值.
	 */
	[[nodiscard]] static uint16_t _decodeChannel(
		const uint8_t *frame,
		const uint8_t channel)
	{
		const uint32_t bit_offset = static_cast<uint32_t>(channel) * 11U;
		const uint8_t byte_index  = 1U + static_cast<uint8_t>(bit_offset >> 3U);
		const uint8_t shift		  = static_cast<uint8_t>(bit_offset & 0x07U);

		const uint32_t packed = static_cast<uint32_t>(frame[byte_index]) | (static_cast<uint32_t>(frame[byte_index + 1U]) << 8U) | (static_cast<uint32_t>(frame[byte_index + 2U]) << 16U);

		return static_cast<uint16_t>((packed >> shift) & 0x07FFU);
	}

	/**
	 * @brief 将原始通道值转换为二档拨杆位置.
	 *
	 * @param raw_value S.BUS 原始通道值.
	 * @return 二档拨杆位置.
	 */
	[[nodiscard]] static uint8_t _decodeTwoPosition(const uint16_t raw_value)
	{
		return raw_value < FSi6XConfig::SBUSProtocol::CHANNEL_CENTER
				   ? FSi6XConfig::SWITCH_LOW
				   : FSi6XConfig::SWITCH_HIGH;
	}

	/**
	 * @brief 将原始通道值转换为三档拨杆位置.
	 *
	 * @param raw_value S.BUS 原始通道值.
	 * @return 三档拨杆位置.
	 */
	[[nodiscard]] static uint8_t _decodeThreePosition(const uint16_t raw_value)
	{
		constexpr uint16_t low_boundary =
			(FSi6XConfig::SBUSProtocol::CHANNEL_MIN + FSi6XConfig::SBUSProtocol::CHANNEL_CENTER) / 2U;
		constexpr uint16_t high_boundary =
			(FSi6XConfig::SBUSProtocol::CHANNEL_CENTER + FSi6XConfig::SBUSProtocol::CHANNEL_MAX) / 2U;

		if (raw_value < low_boundary)
			return FSi6XConfig::SWITCH_LOW;

		if (raw_value > high_boundary)
			return FSi6XConfig::SWITCH_HIGH;

		return FSi6XConfig::SWITCH_MID;
	}

	/**
	 * @brief 处理 BSP 串口接收完成回调.
	 *
	 * 只接收完整且有效的 S.BUS 帧. 帧头, 帧尾, 失控标志或通道范围异常时不刷新 daemon.
	 *
	 * 无参签名与 USARTInstance::ModuleCallback 一致.
	 */
	static void _usartRxCallback()
	{
		auto *fsi6x_instance = _callbackOwner();
		if (fsi6x_instance == nullptr)
			return;

		auto &dependency		 = fsi6x_instance->_instance.dependency;
		auto *usart_instance = dependency.usart_instance;
		if (usart_instance == nullptr)
			return;

		if (usart_instance->GetLastRxSize() != FSi6XConfig::SBUSProtocol::FRAME_LEN)
			return;

		const uint8_t *frame = usart_instance->GetRxBuffer();
		if (frame == nullptr)
			return;

		if (frame[0] != FSi6XConfig::SBUSProtocol::FRAME_HEAD ||
			frame[24] != FSi6XConfig::SBUSProtocol::FRAME_END)
			return;

		// 完整帧已明确报告丢帧或失控时，立即撤销输入许可，
		// 不继续等待接收超时。
		if ((frame[23] &
			 (FSi6XConfig::SBUSProtocol::FLAG_FRAME_LOST |
			  FSi6XConfig::SBUSProtocol::FLAG_FAIL_SAFE)) != 0U)
		{
			dependency.frame_valid = false;
			return;
		}

		std::array<uint16_t, FSi6XConfig::SBUSProtocol::CHANNEL_NUM> raw_channel{};
		for (uint8_t i = 0U; i < FSi6XConfig::SBUSProtocol::CHANNEL_NUM; i++)
		{
			raw_channel[i] = _decodeChannel(frame, i);

			if (raw_channel[i] < FSi6XConfig::SBUSProtocol::CHANNEL_MIN ||
				raw_channel[i] > FSi6XConfig::SBUSProtocol::CHANNEL_MAX)
				return;
		}

		for (uint8_t i = 0U; i < FSi6XConfig::ANALOG_CHANNEL_NUM; i++)
		{
			dependency.receive_channel[i] =
				static_cast<int16_t>(raw_channel[i] - FSi6XConfig::SBUSProtocol::CHANNEL_CENTER);
		}

		dependency.receive_switch_position[FSi6XConfig::SWA] = _decodeTwoPosition(raw_channel[6]);
		dependency.receive_switch_position[FSi6XConfig::SWB] = _decodeTwoPosition(raw_channel[7]);
		dependency.receive_switch_position[FSi6XConfig::SWC] = _decodeThreePosition(raw_channel[8]);
		dependency.receive_switch_position[FSi6XConfig::SWD] = _decodeTwoPosition(raw_channel[9]);

		dependency.fsi6x_daemon.Reload();

		dependency.last_valid_tick = HAL_GetTick();
		dependency.fsi6x_daemon.Reload();

		// 在所有输入字段更新完成后再置为有效。
		dependency.frame_valid = true;
	}

	/**
	 * @brief 处理 FSi6x 通信超时.
	 *
	 * 离线安全值由 Receive() 根据 isOnline() 生成.
	 *
	 * @param instance 当前 FSi6x 实例.
	 */
	static void _daemonLostCallback(void *instance)
	{
		(void)instance;
	}

	/**
	 * @brief 构造 FSi6x 实例并注册底层 USART.
	 *
	 * 初始化顺序固定: 先初始化 Instance, 再构造 daemon, 最后注册串口回调.
	 *
	 * @param fsi6x_config_instance FSi6x 构造配置.
	 */
	explicit FSi6X(const FSi6XConfig::Config &fsi6x_config_instance)
	{
		auto &attribute	 = _instance.attribute;
		auto &dependency = _instance.dependency;

		attribute.uart_instance = fsi6x_config_instance.uart_instance;
		attribute.daemon_count	 = fsi6x_config_instance.daemon_count;

		dependency.fsi6x_daemon.Init(attribute.daemon_count, this, _daemonLostCallback);

		const USARTInstance::Config usart_config_instance = {
			.uart_handle = attribute.uart_instance,
			.rx_size = FSi6XConfig::SBUSProtocol::FRAME_LEN,
			.callback = _usartRxCallback,
		};

		_callbackOwner() = this;
		dependency.usart_instance = USARTInstance::Register(usart_config_instance);
	}

	/**
	 * @brief 销毁 FSi6x 实例.
	 */
	~FSi6X() = default;

public:
	FSi6X(const FSi6X &)			= delete; ///< 禁止拷贝单例.
	FSi6X &operator=(const FSi6X &) = delete; ///< 禁止赋值单例.

	/**
	 * @brief 获取 FSi6x 单例.
	 *
	 * 首次调用时构造实例并注册 USART. 默认绑定 FSi6XConfig::FSI6X_USART_HANDLE,
	 * 超时计数使用 FSi6XConfig::FSI6X_DAEMON_TIMEOUT.
	 *
	 * @return FSi6x 单例引用.
	 */
	static FSi6X &getInstance()
	{
		constexpr FSi6XConfig::Config fsi6x_config = {
			.uart_instance = FSi6XConfig::FSI6X_USART_HANDLE,
			.daemon_count	= FSi6XConfig::FSI6X_DAEMON_TIMEOUT,
		};

		static FSi6X fsi6x_instance(fsi6x_config);

		return fsi6x_instance;
	}

	/**
	 * @brief 获取任务侧 FSi6x 快照.
	 *
	 * 在线时从中断侧缓存拷贝最新通道和拨杆值. 离线时返回安全零值.
	 *
	 * @return 本次生成的 FSi6x 输出快照.
	 */
	[[nodiscard]] FSi6XConfig::Output Receive()
	{
		auto &output		   = _instance.output;
		const auto &dependency = _instance.dependency;

		// 与工程其他中断快照一致，保存并恢复 PRIMASK；避免同名 task.h 冲突。
		const uint32_t primask = __get_PRIMASK();
		__disable_irq();

		const bool online = isOnline();
		if (online)
		{
			output.channel		   = dependency.receive_channel;
			output.switch_position = dependency.receive_switch_position;
		}
		else
		{
			output = {};
		}

		output.is_online						  = online;
		const FSi6XConfig::Output output_instance = output;

		__set_PRIMASK(primask);

		return output_instance;
	}

	/**
	 * @brief 查询 FSi6x 链路是否在线.
	 *
	 * @return true FSi6x 链路在线.
	 * @return false FSi6x 链路离线.
	 */
	[[nodiscard]] bool isOnline() const
	{
		const uint32_t primask = __get_PRIMASK();
		__disable_irq();

		const auto &dependency	 = _instance.dependency;
		const bool online_status =
		dependency.frame_valid &&
		dependency.fsi6x_daemon.IsOnline() &&
		(HAL_GetTick() - dependency.last_valid_tick
			<= FSi6XConfig::FSI6X_RECEIVE_TIMEOUT_MS);

		__set_PRIMASK(primask);

		return online_status;
	}
};

/** @brief 由 i6x 模块取得一次一致的遥控器输入快照。 */
inline FSi6XConfig::Output ReceiveI6xSnapshot()
{
    return FSi6X::getInstance().Receive();
}

#endif //SENTRY_YT2026_I6X_HPP
