/**
 * @file on_changed_ros_handler.hpp
 * @brief EPH/ION/UTC 低频消息的通用 ROS Handler。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "lingao_gnss_driver/gnss_msg_utils.hpp"
#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/message_conversions.hpp"

namespace lingao::gnss {

template <typename DecoderT, typename RosMessageT, size_t HistoryDepth>
class OnChangedRosHandler : public RosHandlerBase {
public:
    using MessageCallback = std::function<void(const RosMessageT &)>;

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
        SetRequestMode(lingao::xrtk::RequestMode::OnChanged);
        if (m_topic_config.enabled) {
            m_publisher = CreateTransientLocalPublisher<RosMessageT>(
                node, m_topic_config.topic, HistoryDepth);
            EnableQueryOnNewSubscriber(node, m_publisher);
            LGNSS_INFO(node, "%s topic created: %s (OnChanged)",
                       GetMessageName().c_str(), m_topic_config.topic.c_str());
        }
    }

    void SetMessageCallback(MessageCallback callback) {
        m_message_callback = std::move(callback);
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
        FillN4BinaryHeader(
            message.receiver_header, *header, DecoderT::kMessageName, ++m_sequence);
        FillRosMessage(m_decoder.GetData(), message);
        if (m_topic_config.enabled) {
            Publish(m_publisher, message);
        }
        if (m_message_callback) {
            m_message_callback(message);
        }
        return true;
    }

private:
    RosNodeBase *m_node = nullptr;
    DecoderT m_decoder;
    RosPublisher<RosMessageT> m_publisher;
    MessageCallback m_message_callback;
    uint32_t m_sequence = 0;
};

}  // namespace lingao::gnss
