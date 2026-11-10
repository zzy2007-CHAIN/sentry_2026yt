//
// Created by LENOVO on 2026/9/18.
//

#ifndef BASIC_FRAMEWORKSB_2026_DAEMON_H
#define BASIC_FRAMEWORKSB_2026_DAEMON_H

#include <cstdint>
#include <functional>

// 离线回调函数类型：参数是 owner_id
using OfflineCallback = std::function<void(void*)>;

class DaemonInstance {
public:
    // 构造函数不执行注册逻辑，确保安全
    DaemonInstance() : reload_count_(100), temp_count_(100), owner_id_(nullptr), callback_(nullptr)  {}
    /**
     * @brief 初始化并注册到管理器
     * @param reload_count 超时重载值 (10ms 为单位，如 100 代表 1s)
     * @param owner_id 拥有该实例的对象指针 (如 MotorInstance*)
     * @param callback 离线后的回调函数
     */
    void Init(uint16_t reload_count, void* owner_id, OfflineCallback callback) {
        this->reload_count_ = (reload_count == 0) ? 100 : reload_count;
        this->temp_count_ = reload_count_;
        this->owner_id_ = owner_id;
        this->callback_ = callback;

        // 将自己注册进管理器
        RegisterToManager();
    }

    // 喂狗
    void Reload() {
        temp_count_ = reload_count_;
    }

    // 查询是否在线
    bool IsOnline() const {
        return temp_count_ > 0;
    }

    // 内部逻辑：由 Manager 调用进行递减
    void Tick() {
        if (temp_count_ > 0) {
            temp_count_--;
        } else {
            if (callback_) {
                callback_(owner_id_);
            }
        }
    }

private:
    void RegisterToManager(); // 在后面实现

    uint16_t reload_count_;
    uint16_t temp_count_;
    void* owner_id_;
    OfflineCallback callback_;
};


/**
 * @brief Daemon 管理器任务，定期调用所有注册的 Daemon 实例的 Tick() 方法
 * @note 该函数需要在一个独立的线程或定时器中运行，确保定期检查所有 Daemon 的状态
 */
void DaemonManagerTask();

#endif //BASIC_FRAMEWORKSB_2026_DAEMON_H