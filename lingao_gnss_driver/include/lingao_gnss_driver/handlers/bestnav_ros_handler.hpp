/**
 * @file bestnav_ros_handler.hpp
 * @brief BESTNAV (ID:2118) ROS Handler。
 *
 * 继承 SDK MessageHandler 基类，在 DecodeBinary() 中直接构建
 * BESTNAV.msg 和 BESTPOS.msg 并发布。
 *
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <memory>

#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/handlers/navigation/BestNavHandler.hpp"

namespace lingao::gnss {

/**
 * @brief BESTNAV ROS Handler (ID:2118)。
 *
 * 发布话题：
 *   - BESTNAV.msg（话题名由 YAML 配置，默认 "bestnav"）
 *   - BESTPOS.msg（话题名由 YAML 配置，默认 "bestpos"）
 *
 * 同时更新 StdMsgAdapter 和 NtripModule 位置数据。
 */
class BestNavRosHandler : public RosHandlerBase {
public:
    /// BESTPOS 话题配置（独立于 BESTNAV）
    void SetBestPosTopicConfig(const TopicConfig &config) {
        m_bestpos_config = config;
    }

    // --- MessageHandler 接口 ---
    uint16_t GetMessageId() const override { return 2118; }
    const std::string &GetMessageName() const override {
        static const std::string name = "BESTNAV";
        return name;
    }

    bool DecodeBinary(const lingao::xrtk::RawMessage &msg) override;

    // --- RosHandlerBase 接口 ---
    void Initialize(
        RosNodeBase *node,
        std::shared_ptr<StdMsgAdapter> std_adapter,
        std::shared_ptr<NtripModule> ntrip) override;

private:
    RosNodeBase *m_node = nullptr;
    std::shared_ptr<StdMsgAdapter> m_std_adapter;
    std::shared_ptr<NtripModule> m_ntrip;

    /// 发布器
    RosPublisher<rosmsg::BestNav> m_bestnav_pub;
    RosPublisher<rosmsg::BestPos> m_bestpos_pub;

    /// BESTPOS 话题配置
    TopicConfig m_bestpos_config;

    /// 序列号（自增）
    uint32_t m_sequence = 0;
};

}  // namespace lingao::gnss
