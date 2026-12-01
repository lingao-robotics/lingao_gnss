/**
 * @file on_time_ros_handler.hpp
 * @brief 定时请求 N4 报文，并按接收机历元发布原始 ROS 消息。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include "lingao_gnss_driver/gnss_msg_utils.hpp"
#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/message_conversions.hpp"

namespace lingao::gnss {

template <typename DecoderT, typename RosMessageT>
class OnTimeRosHandler : public RosHandlerBase {
public:
    uint16_t GetMessageId() const override { return DecoderT::kMessageId; }

    const std::string &GetMessageName() const override {
        static const std::string name = DecoderT::kMessageName;
        return name;
    }

    void Initialize(
        RosNodeBase *node,
        std::shared_ptr<StdMsgAdapter> /*std_adapter*/,
        std::shared_ptr<NtripModule> /*ntrip*/) override {
        m_node = node;
        m_publisher = CreateSensorPublisher<RosMessageT>(node, m_topic_config.topic, 5);
        SetRequestMode(lingao::xrtk::RequestMode::OnTime, FreqToPeriod(m_topic_config.freq));
        LGNSS_INFO(node, "%s topic created: %s (%.1f Hz)",
                   GetMessageName().c_str(), m_topic_config.topic.c_str(), m_topic_config.freq);
    }

    bool DecodeBinary(const lingao::xrtk::RawMessage &raw) override {
        const auto *header = raw.GetBinaryHeader();
        if (raw.GetMessageId() != GetMessageId() || header == nullptr ||
            header->message_id != GetMessageId() ||
            header->length != raw.GetPayloadSize() ||
            !m_decoder.DecodeBinary(raw)) {
            return false;
        }

        RosMessageT message;
        FillRosHeader(message.header, m_node, m_topic_config.frame_id);
        FillN4BinaryHeader(message.receiver_header, *header, DecoderT::kMessageName, ++m_sequence);
        FillRosMessage(m_decoder.GetData(), message);
        Publish(m_publisher, message);
        return true;
    }

private:
    RosNodeBase *m_node = nullptr;
    DecoderT m_decoder;
    RosPublisher<RosMessageT> m_publisher;
    uint32_t m_sequence = 0;
};

}  // namespace lingao::gnss
