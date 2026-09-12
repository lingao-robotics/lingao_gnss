/**
 * @file ros_handler_base.hpp
 * @brief Handler 适配层基类，定义 ROS Handler 的公共接口。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <string>

#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/subscription_query_state.hpp"
#include "lingao_xrtk_sdk/n4_message_handler.hpp"
#include "lingao_xrtk_sdk/xrtk_device_manager.hpp"

namespace lingao::gnss {

// 前向声明
class StdMsgAdapter;
class NtripModule;

/**
 * @brief 消息话题配置项（从 YAML 加载）。
 */
struct TopicConfig {
    std::string topic;       ///< 话题名
    std::string frame_id;    ///< frame_id
    double freq = 10.0;      ///< 频率 Hz [0.1, 20.0]
    bool enabled = true;     ///< 是否启用话题及对应接收机 Handler
};

/**
 * @brief ROS Handler 适配层基类。
 *
 * 每个子类封装一个 SDK MessageHandler，在 DecodeBinary() 中
 * 直接构建 ROS 消息并发布。
 */
class RosHandlerBase : public lingao::xrtk::N4MessageHandler {
public:
    virtual ~RosHandlerBase() = default;

    /**
     * @brief 初始化 Handler：创建 ROS 发布器。
     * @param node ROS 节点指针
     * @param std_adapter 标准消息适配器（GPSFix/NavSatFix），可为空
     * @param ntrip NTRIP 模块指针，可为空
     */
    virtual void Initialize(
        RosNodeBase *node,
        std::shared_ptr<StdMsgAdapter> std_adapter,
        std::shared_ptr<NtripModule> ntrip) = 0;

    /**
     * @brief 设置话题配置。
     */
    void SetTopicConfig(const TopicConfig &config) { m_topic_config = config; }
    const TopicConfig &GetTopicConfig() const { return m_topic_config; }

    /**
     * @brief 设置非持有型设备管理器，用于 ROS1 新订阅者单次查询。
     */
    void SetDeviceManager(lingao::xrtk::XrtkDeviceManager *device) {
        m_device = device;
    }

protected:
    TopicConfig m_topic_config;

    /**
     * @brief ROS1 监测新增订阅者并查询一次当前低频数据；ROS2 无操作。
     */
    template <typename PublisherT>
    void EnableQueryOnNewSubscriber(
        RosNodeBase *node,
        const PublisherT &publisher) {
#if defined(LINGAO_GNSS_USE_ROS1)
        m_subscription_count_getter = [publisher]() {
            return GetSubscriptionCount(publisher);
        };
        m_query_state.UpdateSubscriptionCount(m_subscription_count_getter());
        m_subscription_timer = CreateWallTimer(
            node, std::chrono::milliseconds(500), [this]() {
                PollSubscriptions();
            });
#else
        (void)node;
        (void)publisher;
#endif
    }

    /// 频率转换为 SDK 周期（秒），并 clamp 到 [0.1, 20.0] Hz
    double FreqToPeriod(double freq) const {
        // 限制范围
        if (freq < 0.1) freq = 0.1;
        if (freq > 20.0) freq = 20.0;
        return 1.0 / freq;
    }

private:
#if defined(LINGAO_GNSS_USE_ROS1)
    void PollSubscriptions() {
        const size_t current_count = m_subscription_count_getter
            ? m_subscription_count_getter()
            : 0;
        m_query_state.UpdateSubscriptionCount(current_count);
        m_query_state.TryQuery(
            m_device != nullptr && m_device->IsRunning(),
            SubscriptionQueryState::Clock::now(),
            [this]() { return m_device->QueryOnce(GetMessageId()); });
    }

    std::function<size_t()> m_subscription_count_getter;
    RosTimer m_subscription_timer;
    SubscriptionQueryState m_query_state;
#endif
    lingao::xrtk::XrtkDeviceManager *m_device = nullptr;
};

}  // namespace lingao::gnss
