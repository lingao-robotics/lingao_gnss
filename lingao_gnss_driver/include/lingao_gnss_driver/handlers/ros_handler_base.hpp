/**
 * @file ros_handler_base.hpp
 * @brief Handler 适配层基类，定义 ROS Handler 的公共接口。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <memory>
#include <string>

#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_xrtk_sdk/message_handler.hpp"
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
    bool enabled = true;     ///< 是否在 YAML 中配置了此话题
};

/**
 * @brief ROS Handler 适配层基类。
 *
 * 每个子类封装一个 SDK MessageHandler，在 DecodeBinary() 中
 * 直接构建 ROS 消息并发布。
 */
class RosHandlerBase : public lingao::xrtk::MessageHandler {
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

protected:
    TopicConfig m_topic_config;

    /// 频率转换为 SDK 周期（秒），并 clamp 到 [0.1, 20.0] Hz
    double FreqToPeriod(double freq) const {
        // 限制范围
        if (freq < 0.1) freq = 0.1;
        if (freq > 20.0) freq = 20.0;
        return 1.0 / freq;
    }
};

}  // namespace lingao::gnss
