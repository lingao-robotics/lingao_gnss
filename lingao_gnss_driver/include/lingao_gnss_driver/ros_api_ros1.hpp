/**
 * @file ros_api_ros1.hpp
 * @brief ROS1 API 封装，提供统一的发布/参数/日志接口。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <memory>
#include <ros/ros.h>
#include <string>
#include <utility>

namespace lingao::gnss {

class RosNodeBase {
public:
    explicit RosNodeBase(const std::string & /*node_name*/)
        : m_nh(), m_private_nh("~") {}
    virtual ~RosNodeBase() = default;

    template <typename MsgT>
    ros::Publisher create_publisher(
        const std::string &topic,
        size_t queue_size = 10,
        bool latch = false) {
        return m_nh.advertise<MsgT>(
            topic, static_cast<uint32_t>(queue_size), latch);
    }

    template <typename T>
    T declare_parameter(const std::string &name, const T &default_value) {
        const std::string param_name = ToRosParamName(name);
        T value;
        if (TryGetParam(param_name, value)) {
            return value;
        }

        m_private_nh.setParam(param_name, default_value);
        return default_value;
    }

    template <typename Rep, typename Period, typename CallbackT>
    ros::WallTimer create_wall_timer(
        const std::chrono::duration<Rep, Period> &period,
        CallbackT &&callback) {
        const auto seconds = std::chrono::duration<double>(period).count();
        return m_nh.createWallTimer(
            ros::WallDuration(seconds),
            [handler = std::forward<CallbackT>(callback)](
                const ros::WallTimerEvent &) mutable { handler(); });
    }

    ros::Time now() const { return ros::Time::now(); }

private:
    static std::string ToRosParamName(const std::string &name) {
        std::string ros_name = name;
        std::replace(ros_name.begin(), ros_name.end(), '.', '/');
        return ros_name;
    }

    template <typename T>
    bool TryGetParam(const std::string &name, T &value) {
        if (m_private_nh.getParam(name, value)) {
            return true;
        }

        if (m_nh.getParam(name, value)) {
            return true;
        }
        return false;
    }

    ros::NodeHandle m_nh;
    ros::NodeHandle m_private_nh;
};

using RosNodePtr = std::shared_ptr<RosNodeBase>;
using RosTimer = ros::WallTimer;

inline void RosInit(int argc, char **argv) {
    ros::init(argc, argv, "gnss_driver_node");
}

inline void RosSpin(const RosNodePtr & /*node*/) {
    ros::spin();
}

inline void RosShutdown() {
    ros::shutdown();
}

/// ROS1 日志宏（保持与 ROS2 调用风格一致）
#define LGNSS_INFO(node, ...)  ROS_INFO(__VA_ARGS__)
#define LGNSS_WARN(node, ...)  ROS_WARN(__VA_ARGS__)
#define LGNSS_ERROR(node, ...) ROS_ERROR(__VA_ARGS__)
#define LGNSS_DEBUG(node, ...) ROS_DEBUG(__VA_ARGS__)

template <typename MsgT>
using RosPublisher = ros::Publisher;

template <typename MsgT>
inline RosPublisher<MsgT> CreatePublisher(
    RosNodeBase *node,
    const std::string &topic,
    size_t queue_size = 10) {
    return node->create_publisher<MsgT>(topic, queue_size);
}

template <typename MsgT>
inline RosPublisher<MsgT> CreateSensorPublisher(
    RosNodeBase *node,
    const std::string &topic,
    size_t queue_size) {
    return node->create_publisher<MsgT>(topic, queue_size);
}

template <typename MsgT>
inline RosPublisher<MsgT> CreateTransientLocalPublisher(
    RosNodeBase *node,
    const std::string &topic,
    size_t queue_size) {
    return node->create_publisher<MsgT>(topic, queue_size, true);
}

template <typename MsgT>
inline void Publish(const RosPublisher<MsgT> &pub, const MsgT &msg) {
    if (pub) {
        pub.publish(msg);
    }
}

inline bool HasSubscribers(const ros::Publisher &pub) {
    return pub && pub.getNumSubscribers() > 0;
}

inline size_t GetSubscriptionCount(const ros::Publisher &pub) {
    return pub ? pub.getNumSubscribers() : 0;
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
