#ifndef _EVENT_GROUP_H_
#define _EVENT_GROUP_H_

#include <string>
#include <mutex>
#include <deque>
#include <memory>
#include <cstdint>
#include <queue>
#include <functional>
#include <atomic>
#include <condition_variable>

#define pdFALSE false
#define pdTRUE true
#define portMAX_DELAY 0

using EventBits_t = uint32_t;

class EventGroup {
private:
    // std::atomic<EventBits_t> event_bits_{0};
    EventBits_t event_bits_{0};  // 不使用 atomic，因为有 mutex 保护
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    
public:
    // 设置事件位
    void SetBits(EventBits_t bits);
    
    // 清除事件位
    void ClearBits(EventBits_t bits);

    // 等待事件位（核心功能）
    // wait_for_all: true = 等待所有位都设置(AND), false = 等待任意位设置(OR)
    // clear_on_exit: true = 退出时清除匹配的位, false = 不清除
    // timeout_ms: 超时时间(毫秒)，0 = 无限等待
    EventBits_t WaitBits(EventBits_t bits_to_wait, 
                         bool wait_for_all = false,
                         bool clear_on_exit = false,
                         uint32_t timeout_ms = 0);
    
    // 获取并清除事件位（模拟 xEventGroupWaitBits with pdTRUE）
    EventBits_t GetAndClearBits(EventBits_t bits_to_wait);
    
    // 仅获取事件位（不清除）
    EventBits_t GetBits() const;
};

#endif // _EVENT_GROUP_H_