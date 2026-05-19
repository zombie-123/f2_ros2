#include "event_group.h"

// 设置事件位
void EventGroup::SetBits(EventBits_t bits) {
    // event_bits_.fetch_or(bits, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(mutex_);
        event_bits_ |= bits;
    }
    // 唤醒所有等待的线程
    cv_.notify_all();
}

// 清除事件位
void EventGroup::ClearBits(EventBits_t bits) {
    // event_bits_.fetch_and(~bits, std::memory_order_release);
    std::lock_guard<std::mutex> lock(mutex_);
    event_bits_ &= ~bits;
}

// 等待事件位（阻塞）
EventBits_t EventGroup::WaitBits(EventBits_t bits_to_wait, 
                                  bool wait_for_all,
                                  bool clear_on_exit,
                                  uint32_t timeout_ms) {
    std::unique_lock<std::mutex> lock(mutex_);
    
    auto condition = [this, bits_to_wait, wait_for_all]() {
        if (wait_for_all) {
            // AND: 所有位都必须设置
            return (event_bits_ & bits_to_wait) == bits_to_wait;
        } else {
            // OR: 任意位设置即可
            return (event_bits_ & bits_to_wait) != 0;
        }
    };
    
    // 等待条件满足
    if (timeout_ms == 0) {
        // 无限等待
        cv_.wait(lock, condition);
    } else {
        // 有超时限制
        cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), condition);
    }
    
    // 获取当前匹配的位
    EventBits_t matched = event_bits_ & bits_to_wait;
    
    // 如果需要，清除匹配的位
    if (clear_on_exit && matched) {
        event_bits_ &= ~matched;
    }
    
    return matched;
}

// 获取并清除事件位（模拟 xEventGroupWaitBits with pdTRUE）
EventBits_t EventGroup::GetAndClearBits(EventBits_t bits_to_wait) {
    // EventBits_t current = event_bits_.load(std::memory_order_acquire);
    // EventBits_t matched = current & bits_to_wait;
    
    // if (matched) {
    //     // 清除匹配的位
    //     event_bits_.fetch_and(~matched, std::memory_order_release);
    // }
    
    // return matched;

    std::lock_guard<std::mutex> lock(mutex_);
    EventBits_t matched = event_bits_ & bits_to_wait;
    
    if (matched) {
        event_bits_ &= ~matched;
    }
    
    return matched;
}

// 仅获取事件位（不清除）
EventBits_t EventGroup::GetBits() const {
    // return event_bits_.load(std::memory_order_acquire);

    std::lock_guard<std::mutex> lock(mutex_);
    return event_bits_;
}