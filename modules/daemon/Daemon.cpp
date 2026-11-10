//
// Created by LENOVO on 2026/9/18.
//
#pragma once
#include "Daemon.h"
#include <array>

class DaemonManager {
public:
    //最大守护实例数量，编译期常量，uint8_t 类型，值为64
    static constexpr uint8_t MAX_DAEMON_CNT = 64;
    //单例模式：静态局部变量，首次调用时构造，返回引用。
    static DaemonManager& Instance() {
        static DaemonManager instance;
        return instance;
    }

    // 注册实例接收 DaemonInstance 指针。
    //如果当前索引小于最大数量，将指针存入数组，索引自增，返回 true。
    //否则返回 false，表示注册失败（数组已满）。
    bool Register(DaemonInstance* daemon) {
        if (current_idx_ < MAX_DAEMON_CNT) {
            daemons_[current_idx_++] = daemon;
            return true;
        }
        return false;
    }
    // RTOS 任务调用
    //遍历已注册的 daemon（0 到 current_idx_-1）
    //如果指针非空，调用其 Tick() 方法
    void Update() {
        for (size_t i = 0; i < current_idx_; ++i) {
            if (daemons_[i]) {
                daemons_[i]->Tick();
            }
        }
    }

private:
    DaemonManager() : current_idx_(0) {
        daemons_.fill(nullptr);
    }

    std::array<DaemonInstance*, MAX_DAEMON_CNT> daemons_;
    uint8_t current_idx_;
};

// 实现 Daemon 的注册逻辑
//实现 DaemonInstance 的私有方法 RegisterToManager
//调用 DaemonManager 单例的 Register，传入 this 指针。注意没有检查返回值。
void DaemonInstance::RegisterToManager()
{
    DaemonManager::Instance().Register(this);
}
//定义一个任务函数，调用管理器的 Update。这个函数应该在 RTOS 任务中被周期性调用
void DaemonManagerTask()
{
    DaemonManager::Instance().Update();
}