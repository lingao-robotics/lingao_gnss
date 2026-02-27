/**
 * @file bestnavh_ros_handler.hpp
 * @brief BESTNAVH (ID:2119) ROS Handler。
 *
 * 与 BestNavRosHandler 结构相同（Payload 一致），仅消息 ID 和话题名不同。
 *
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <memory>

#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/handlers/navigation/BestNavHHandler.hpp"

namespace lingao::gnss {

/**
 * @brief BESTNAVH ROS Handler (ID:2119)。
 *
 * 发布话题：
 *   - BESTNAV.msg（话题名默认 "bestnavh"）
 *   - BESTPOS.msg（话题名默认 "bestposh"）
 */
class BestNavHRosHandler : public RosHandlerBase {
public:
    void SetBestPosTopicConfig(const TopicConfig &config) {
        m_bestpos_config = config;
    }

    uint16_t GetMessageId() const override { return 2119; }
    const std::string &GetMessageName() const override {
        static const std::string name = "BESTNAVH";
        return name;
    }

    bool DecodeBinary(const lingao::xrtk::RawMessage &msg) override;

    void Initialize(
        RosNodeBase *node,
        std::shared_ptr<StdMsgAdapter> std_adapter,
        std::shared_ptr<NtripModule> ntrip) override;

private:
    RosNodeBase *m_node = nullptr;
    std::shared_ptr<StdMsgAdapter> m_std_adapter;
    std::shared_ptr<NtripModule> m_ntrip;

    RosPublisher<rosmsg::BestNav> m_bestnav_pub;
    RosPublisher<rosmsg::BestPos> m_bestpos_pub;

    TopicConfig m_bestpos_config;
    uint32_t m_sequence = 0;
};

}  // namespace lingao::gnss
