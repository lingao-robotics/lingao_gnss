/**
 * @file heading_ros_handler.hpp
 * @brief HEADING (UNIHEADING ID:972) ROS Handler。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <memory>

#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/handlers/heading/UNIHeadingHandler.hpp"

namespace lingao::gnss {

/**
 * @brief HEADING ROS Handler (UNIHEADING ID:972)。
 *
 * SDK UNIHEADINGPayload → HEADING.msg。
 * SDK 字段差异在此层适配：
 *   - stn_id → rover_stn_id
 *   - sol_source → 默认值填充
 */
class HeadingRosHandler : public RosHandlerBase {
public:
    uint16_t GetMessageId() const override { return 972; }
    const std::string &GetMessageName() const override {
        static const std::string name = "UNIHEADING";
        return name;
    }

    bool DecodeBinary(const lingao::xrtk::RawMessage &msg) override;

    void Initialize(
        RosNodeBase *node,
        std::shared_ptr<StdMsgAdapter> std_adapter,
        std::shared_ptr<NtripModule> ntrip) override;

private:
    RosNodeBase *m_node = nullptr;
    RosPublisher<rosmsg::Heading> m_heading_pub;
    uint32_t m_sequence = 0;
};

}  // namespace lingao::gnss
