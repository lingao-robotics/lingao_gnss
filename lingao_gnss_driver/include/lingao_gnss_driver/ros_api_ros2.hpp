/**
 * @file ros_api_ros2.hpp
 * @brief ROS2 API 封装，提供统一的发布/参数/日志接口。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <chrono>
#include <cstddef>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <utility>

namespace lingao::gnss {

using RosNodeBase = rclcpp::Node;
using RosNodePtr = std::shared_ptr<RosNodeBase>;
using RosTimer = rclcpp::TimerBase::SharedPtr;

inline void RosInit(int argc, char **argv) {
    rclcpp::init(argc, argv);
}

inline void RosSpin(const RosNodePtr &node) {
    rclcpp::spin(node);
}

inline void RosShutdown() {
    rclcpp::shutdown();
}

/// ROS2 日志宏简化
#define LGNSS_INFO(node, ...)  RCLCPP_INFO(node->get_logger(), __VA_ARGS__)
#define LGNSS_WARN(node, ...)  RCLCPP_WARN(node->get_logger(), __VA_ARGS__)
#define LGNSS_ERROR(node, ...) RCLCPP_ERROR(node->get_logger(), __VA_ARGS__)
#define LGNSS_DEBUG(node, ...) RCLCPP_DEBUG(node->get_logger(), __VA_ARGS__)

template <typename MsgT>
using RosPublisher = typename rclcpp::Publisher<MsgT>::SharedPtr;

template <typename MsgT>
inline RosPublisher<MsgT> CreatePublisher(
    RosNodeBase *node,
    const std::string &topic,
    size_t queue_size = 10) {
    return node->create_publisher<MsgT>(topic, rclcpp::QoS(queue_size));
}

template <typename MsgT>
inline RosPublisher<MsgT> CreateSensorPublisher(
    RosNodeBase *node,
    const std::string &topic,
    size_t queue_size) {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(queue_size));
    qos.best_effort().durability_volatile();
    return node->create_publisher<MsgT>(topic, qos);
}

template <typename MsgT>
inline RosPublisher<MsgT> CreateTransientLocalPublisher(
    RosNodeBase *node,
    const std::string &topic,
    size_t queue_size) {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(queue_size));
    qos.reliable().transient_local();
    return node->create_publisher<MsgT>(topic, qos);
}

template <typename MsgT>
inline void Publish(const RosPublisher<MsgT> &pub, const MsgT &msg) {
    if (pub) {
        pub->publish(msg);
    }
}

/// 检查发布器是否有订阅者
template <typename PublisherT>
inline bool HasSubscribers(const PublisherT &pub) {
    return pub && pub->get_subscription_count() > 0;
}

template <typename PublisherT>
inline size_t GetSubscriptionCount(const PublisherT &pub) {
    return pub ? pub->get_subscription_count() : 0;
}

template <typename Rep, typename Period, typename CallbackT>
inline RosTimer CreateWallTimer(
    RosNodeBase *node,
    const std::chrono::duration<Rep, Period> &period,
    CallbackT &&callback) {
    return node->create_wall_timer(period, std::forward<CallbackT>(callback));
}

template <typename T>
inline T DeclareParameter(
    RosNodeBase *node,
    const std::string &name,
    const T &default_value) {
    return node->declare_parameter<T>(name, default_value);
}

}  // namespace lingao::gnss
