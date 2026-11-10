#ifndef BASIC_FRAMEWORKSB_2026_MESSAGE_CENTER_H
#define BASIC_FRAMEWORKSB_2026_MESSAGE_CENTER_H

/**
 * @file message_center.h
 * @brief 优化版消息中心 (Embedded C++11)
 */

#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <type_traits>

/**
 * @brief 订阅者基类 (不带模板，方便 Topic 管理链表)
 */
class SubscriberBase {
public:
    virtual ~SubscriberBase() {}
    virtual void internalPush(const void* data) = 0;
    SubscriberBase* next = nullptr;
};

/**
 * @brief 模板订阅者类
 * @tparam T 消息类型 (推荐使用 POD 结构体)
 */
template <typename T, uint8_t QueueSize = 1>
class Subscriber : public SubscriberBase {
    static_assert(std::is_trivially_copyable<T>::value, "Data type must be trivially copyable for MessageCenter");

public:
    Subscriber() : front_idx(0), back_idx(0), temp_size(0) {
        // 优化：一次性申请连续内存，避免指针数组
        buffer = (T*)std::malloc(sizeof(T) * QueueSize);
    }

    ~Subscriber() { std::free(buffer); }

    /**
     * @brief 获取消息 (Pop)
     * @return 1: 成功, 0: 队列为空
     */
    uint8_t getMessage(T* out_data) {
        if (temp_size == 0) return 0;

        *out_data = buffer[front_idx];
        front_idx = (front_idx + 1) % QueueSize;
        temp_size--;
        return 1;
    }

    void internalPush(const void* data) override {
        if (temp_size == QueueSize) {
            front_idx = (front_idx + 1) % QueueSize;
            temp_size--;
        }
        // 直接拷贝到连续缓冲区中
        buffer[back_idx] = *static_cast<const T*>(data);
        back_idx = (back_idx + 1) % QueueSize;
        temp_size++;
    }

private:
    T* buffer;
    uint8_t front_idx;
    uint8_t back_idx;
    uint8_t temp_size;
};

/**
 * @brief 话题类
 */
class Topic {
public:
    static constexpr uint8_t MAX_NAME_LEN = 31;

    Topic(const char* name, uint8_t size) : data_size(size), head(nullptr), next_topic(nullptr) {
        std::strncpy(topic_name, name, MAX_NAME_LEN);
        topic_name[MAX_NAME_LEN] = '\0';
    }

    /**
     * @brief 类型安全的发布接口
     */
    template <typename T>
    void publish(const T& data) {
        // 运行时安全检查：防止同一个名字的话题发布了不同长度的数据
        if (sizeof(T) != data_size) return;

        SubscriberBase* iter = head;
        while (iter) {
            iter->internalPush(&data);
            iter = iter->next;
        }
    }

    const char* getName() const { return topic_name; }
    uint8_t getSize() const { return data_size; }

    char topic_name[MAX_NAME_LEN + 1];
    uint8_t data_size;
    SubscriberBase* head; // 订阅者链表
    Topic* next_topic;    // 全局话题链表
};

/**
 * @brief 消息中心 (单例)
 */
class MessageCenter {
public:
    static MessageCenter& instance() {
        static MessageCenter inst;
        return inst;
    }

    /**
     * @brief 注册话题 (通常由发布者调用)
     */
    template <typename T>
    Topic* registerTopic(const char* name) {
        Topic* t = findTopic(name);
        if (t) return t;

        // 仅在初始化阶段 malloc
        Topic* new_topic = new Topic(name, sizeof(T));
        new_topic->next_topic = root.next_topic;
        root.next_topic = new_topic;
        return new_topic;
    }

    /**
     * @brief 订阅话题 (核心优化：直接返回强类型订阅者)
     */
    template <typename T, uint8_t QSize = 1>
    Subscriber<T, QSize>* subscribe(const char* name) {
        Topic* t = registerTopic<T>(name);
        Subscriber<T, QSize>* sub = new Subscriber<T, QSize>();

        // 挂载到话题的订阅链表
        sub->next = t->head;
        t->head = sub;
        return sub;
    }

    /**
     * @brief 极简发布接口：直接通过名字发布，无需保留 Topic 指针
     */
    template <typename T>
    void publish(const char* name, const T& data) {
        Topic* t = findTopic(name);
        if (t) t->publish(data);
    }

private:
    MessageCenter() : root("root", 0) {}

    Topic* findTopic(const char* name) {
        Topic* curr = root.next_topic;
        while (curr) {
            if (std::strcmp(curr->topic_name, name) == 0) return curr;
            curr = curr->next_topic;
        }
        return nullptr;
    }
    Topic root;
};

#endif //BASIC_FRAMEWORKSB_2026_MESSAGE_CENTER_H