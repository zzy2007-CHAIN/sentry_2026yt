/**
 * @file can_comm.h
 * @brief 基于 FDCAN 的多机通讯模块 C++ 封装
 * @details 采用自定义协议：帧头('s') + 数据长度 + 数据体 + CRC8(SHT75) + 帧尾('e')。
 *          利用模板技术支持任意结构体发送与接收，内置状态机处理分包。
 * @author Refactored Developer
 * @date 2026-04-16
 */

#pragma once

#include "bsp_can.h"
#include "Daemon.h"
#include "crc8.h" // 引用你提供的 CRC8 接口
#include <cstdint>
#include <cstring>

/* 协议常量定义 */
static constexpr uint8_t FRAME_HEADER = 's';
static constexpr uint8_t FRAME_TAIL   = 'e';
static constexpr uint8_t OFFSET_SIZE  = 4;   ///< Header(1) + Len(1) + CRC(1) + Tail(1)
static constexpr uint8_t MAX_BUF_SIZE = 64;  ///< 最大缓冲区长度

/**
 * @enum RxState
 * @brief 接收状态机状态枚举
 */
enum class RxState {
    WAIT_HEADER, ///< 等待帧头
    RECEIVING    ///< 正在接收数据包
};

/**
 * @class CanComm
 * @brief CAN 通讯模板类
 * @tparam SendT 发送结构体类型
 * @tparam RecvT 接收结构体类型
 */
template <typename SendT, typename RecvT>
class CanComm {
public:
    /**
     * @struct Config
     * @brief 初始化配置参数
     */
    struct Config {
        bsp::FdcanConfig can_config; ///< BSP CAN 配置
        uint16_t daemon_reload;       ///< 守护进程超时计数值
    };

    CanComm()
        : can_ins_(nullptr),
          rx_state_(RxState::WAIT_HEADER),
          cur_rx_len_(0),
          update_flag_(false),
          inited_(false) {}

    /**
     * @brief 构造并初始化 CanComm 实例
     * @param config 配置结构体
     */
    explicit CanComm(Config config) : CanComm() { Init(config); }

    /**
     * @brief 初始化（支持默认构造后再初始化）
     * @param config 配置结构体
     */
    void Init(Config config)
    {
        // 编译期检查结构体大小，防止溢出
        static_assert(sizeof(SendT) + OFFSET_SIZE <= MAX_BUF_SIZE, "Send structure too large!");
        static_assert(sizeof(RecvT) + OFFSET_SIZE <= MAX_BUF_SIZE, "Recv structure too large!");

        ResetRx();
        update_flag_ = false;

        // 预填充发送缓冲区固定位
        tx_buf_[0] = FRAME_HEADER;
        tx_buf_[1] = sizeof(SendT);
        tx_buf_[sizeof(SendT) + OFFSET_SIZE - 1] = FRAME_TAIL;

        // 配置 CAN 实例 ID 为当前类指针，用于回调定位
        config.can_config.owner_id = this;
        config.can_config.callback = [](bsp::FdcanInstance* ins) {
            static_cast<CanComm*>(ins->id)->RxCallback(ins);
        };

        can_ins_ = bsp::FdcanManager::Instance().Register(config.can_config);

        // 注册守护进程
        daemon_ins_.Init(config.daemon_reload, this, [](void* obj) { static_cast<CanComm*>(obj)->ResetRx();});
        inited_ = true;
    }

    /**
     * @brief 发送数据包
     * @param data 待发送的结构体数据
     */
    void Send(const SendT& data) {
        if (!inited_ || can_ins_ == nullptr) {
            return;
        }
        // 1. 拷贝数据到缓冲区
        std::memcpy(tx_buf_ + 2, &data, sizeof(SendT));

        // 2. 使用提供的 SHT75 CRC8 算法计算校验码
        uint8_t crc = crc_8(tx_buf_ + 2, sizeof(SendT));
        tx_buf_[2 + sizeof(SendT)] = crc;

        // 3. 分包发送（FDCAN 传统模式每包 8 字节）
        uint8_t total_len = sizeof(SendT) + OFFSET_SIZE;
        for (uint8_t i = 0; i < total_len; i += 8) {
            uint8_t send_len = (total_len - i >= 8) ? 8 : (total_len - i);
            can_ins_->SetDLC(send_len);
            std::memcpy(can_ins_->tx_buff, tx_buf_ + i, send_len);
            can_ins_->Transmit(100); // 发送函数，参数为超时时间
        }
    }

    /**
     * @brief 尝试获取最新收到的数据
     * @param dest 目标存储变量引用
     * @return bool 是否成功获取新数据
     */
    bool Get(RecvT& dest)
    {
        if (update_flag_)
        {
            std::memcpy(&dest, &unpacked_data_, sizeof(RecvT));
            update_flag_ = false;
            return true;
        }
        return false;
    }

    /**
     * @brief 检查通讯是否在线
     * @return uint8_t 1:在线 0:离线
     */
    uint8_t IsOnline() const {
        return daemon_ins_.IsOnline();
    }

private:
    /**
     * @brief 内部接收回调，由 BSP 层触发
     */
    void RxCallback(bsp::FdcanInstance* ins) {
        if (!inited_) {
            return;
        }
        // 1. 处理帧头识别
        if (rx_state_ == RxState::WAIT_HEADER) {
            if (ins->rx_buff[0] == FRAME_HEADER && ins->rx_buff[1] == sizeof(RecvT)) {
                rx_state_ = RxState::RECEIVING;
                cur_rx_len_ = 0;
            } else {
                return;
            }
        }

        // 2. 拼接数据
        if (rx_state_ == RxState::RECEIVING) {
            uint8_t target_len = sizeof(RecvT) + OFFSET_SIZE;
            if (cur_rx_len_ + ins->rx_len > target_len) {
                ResetRx();
                return;
            }

            std::memcpy(rx_buf_ + cur_rx_len_, ins->rx_buff, ins->rx_len);
            cur_rx_len_ += ins->rx_len;

            // 3. 接收完成校验
            if (cur_rx_len_ == target_len) {
                if (rx_buf_[target_len - 1] == FRAME_TAIL) {
                    uint8_t calc_crc = crc_8(rx_buf_ + 2, sizeof(RecvT));
                    if (calc_crc == rx_buf_[target_len - 2]) {
                        std::memcpy(&unpacked_data_, rx_buf_ + 2, sizeof(RecvT));
                        update_flag_ = true;
                        daemon_ins_.Reload();
                    }
                }
                ResetRx();
            }
        }
    }

    /**
     * @brief 重置接收状态机
     */
    void ResetRx()
    {
        rx_state_ = RxState::WAIT_HEADER;
        cur_rx_len_ = 0;
    }

    bsp::FdcanInstance* can_ins_;
    DaemonInstance daemon_ins_;

    uint8_t tx_buf_[MAX_BUF_SIZE];
    uint8_t rx_buf_[MAX_BUF_SIZE];
    RecvT unpacked_data_;

    RxState rx_state_;
    uint8_t cur_rx_len_;
    bool update_flag_;
    bool inited_;
};
