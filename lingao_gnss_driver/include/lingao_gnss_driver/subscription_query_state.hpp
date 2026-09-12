/**
 * @file subscription_query_state.hpp
 * @brief ROS1 低频消息新增订阅者查询的状态机。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <chrono>
#include <cstddef>

namespace lingao::gnss {

class SubscriptionQueryState {
public:
    using Clock = std::chrono::steady_clock;

    void UpdateSubscriptionCount(size_t current_count) {
        if (current_count > m_last_subscription_count) {
            m_pending_queries += current_count - m_last_subscription_count;
        } else if (current_count == 0) {
            m_pending_queries = 0;
        }
        m_last_subscription_count = current_count;
    }

    template <typename QueryCallbackT>
    bool TryQuery(
        bool receiver_running,
        Clock::time_point now,
        QueryCallbackT &&query_callback) {
        if (!receiver_running || m_pending_queries == 0 ||
            (m_has_query_attempt &&
             now - m_last_query_attempt < std::chrono::seconds(1))) {
            return false;
        }

        m_has_query_attempt = true;
        m_last_query_attempt = now;
        if (query_callback()) {
            --m_pending_queries;
        }
        return true;
    }

    size_t PendingQueries() const { return m_pending_queries; }

private:
    size_t m_last_subscription_count = 0;
    size_t m_pending_queries = 0;
    bool m_has_query_attempt = false;
    Clock::time_point m_last_query_attempt;
};

}  // namespace lingao::gnss
