/**
 * @file heading_ros_handler.cpp
 * @brief HEADING (UNIHEADING ID:972) ROS Handler 实现。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/handlers/heading_ros_handler.hpp"

#include "lingao_gnss_driver/gnss_msg_utils.hpp"
#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_xrtk_sdk/handlers/heading/UNIHeadingHandler.hpp"

namespace lingao::gnss {

void HeadingRosHandler::Initialize(
    RosNodeBase *node,
    std::shared_ptr<StdMsgAdapter> /*std_adapter*/,
    std::shared_ptr<NtripModule> /*ntrip*/) {

    m_node = node;

    if (m_topic_config.enabled) {
        m_heading_pub = CreatePublisher<rosmsg::Heading>(node, m_topic_config.topic, 10);
        LGNSS_INFO(node, "HEADING topic created: %s (%.1f Hz)",
                   m_topic_config.topic.c_str(), m_topic_config.freq);
    }

    double period = FreqToPeriod(m_topic_config.freq);
    SetRequestMode(lingao::xrtk::RequestMode::OnTime, period);
}

bool HeadingRosHandler::DecodeBinary(const lingao::xrtk::RawMessage &msg) {
    if (msg.GetPayloadSize() < sizeof(lingao::xrtk::UNIHEADINGPayload)) {
        return false;
    }

    // 无订阅者则跳过
    if (!HasSubscribers(m_heading_pub)) {
        return true;
    }

    const auto *payload =
        reinterpret_cast<const lingao::xrtk::UNIHEADINGPayload *>(msg.GetPayload());
    const auto *header = msg.GetBinaryHeader();
    if (!header) {
        return false;
    }

    ++m_sequence;

    auto heading = rosmsg::Heading();

    // ROS Header + GNSS Header
    FillRosHeader(heading.header, m_node, m_topic_config.frame_id);
    FillGnssHeader(heading.gnss_header, header, "HEADING", m_sequence);

    // 解算信息
    FillSolutionStatus(heading.sol_status, payload->sol_status);
    FillPosVelType(heading.pos_type, payload->pos_type);

    // 航向数据
    heading.length = payload->baseline_len;
    heading.heading = payload->heading;
    heading.pitch = payload->pitch;
    heading.reserved = payload->reserved_1;
    heading.heading_stdev = payload->heading_std;
    heading.pitch_stdev = payload->pitch_std;

    // SDK stn_id → msg rover_stn_id（保持 API 兼容）
    heading.rover_stn_id = StnIdToString(payload->stn_id);

    // 卫星信息
    heading.num_sv_tracked = payload->num_sats;
    heading.num_sv_in_sol = payload->num_sol_sats;
    heading.num_sv_obs = payload->num_obs;
    heading.num_sv_multi = payload->num_multi;

    // sol_source: SDK 无此字段，填默认值
    heading.sol_source.source = 0;

    // 扩展状态
    heading.ext_sol_status.status = payload->ext_sol_stat;

    // 信号掩码
    heading.galileo_beidou_sig_mask = payload->gal_bds3_mask;
    heading.gps_glonass_sig_mask = payload->gps_glo_bds2_mask;

    Publish(m_heading_pub, heading);
    return true;
}

}  // namespace lingao::gnss
