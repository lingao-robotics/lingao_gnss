/**
 * @file obsvm_ros_handler.cpp
 * @brief OBSVM (ID:12) ROS Handler 实现。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/handlers/obsvm_ros_handler.hpp"

#include "lingao_gnss_driver/gnss_msg_utils.hpp"
#include "lingao_gnss_driver/message_conversions.hpp"

namespace lingao::gnss {

void ObsvMRosHandler::Initialize(
    RosNodeBase *node,
    std::shared_ptr<StdMsgAdapter> /*std_adapter*/,
    std::shared_ptr<NtripModule> /*ntrip*/) {
    m_node = node;
    m_publisher = CreateSensorPublisher<rosmsg::ObsvM>(
        node, m_topic_config.topic, 5);
    SetRequestMode(
        lingao::xrtk::RequestMode::OnTime,
        FreqToPeriod(m_topic_config.freq));
    LGNSS_INFO(node, "OBSVM topic created: %s (%.1f Hz)",
               m_topic_config.topic.c_str(), m_topic_config.freq);
}

bool ObsvMRosHandler::DecodeBinary(const lingao::xrtk::RawMessage &raw) {
    const auto *header = raw.GetBinaryHeader();
    if (raw.GetMessageId() != GetMessageId() || header == nullptr ||
        header->message_id != GetMessageId() ||
        header->length != raw.GetPayloadSize() ||
        !m_decoder.DecodeBinary(raw)) {
        return false;
    }

    rosmsg::ObsvM message;
    FillRosHeader(message.header, m_node, m_topic_config.frame_id);
    FillN4BinaryHeader(
        message.receiver_header, *header,
        lingao::xrtk::ObsvMHandler::kMessageName, ++m_sequence);
    FillRosMessage(m_decoder.GetData(), message);
    Publish(m_publisher, message);
    return true;
}

}  // namespace lingao::gnss
