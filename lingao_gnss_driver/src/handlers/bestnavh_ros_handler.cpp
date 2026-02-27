/**
 * @file bestnavh_ros_handler.cpp
 * @brief BESTNAVH (ID:2119) ROS Handler 实现。
 *
 * 与 BestNavRosHandler 逻辑完全一致（Payload 结构相同），
 * 仅消息 ID 和默认话题名不同。
 *
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/handlers/bestnavh_ros_handler.hpp"

#include "lingao_gnss_driver/gnss_msg_utils.hpp"
#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/ntrip_module.hpp"
#include "lingao_gnss_driver/std_msg_adapter.hpp"
#include "lingao_xrtk_sdk/handlers/navigation/BestNavHHandler.hpp"

namespace lingao::gnss {

void BestNavHRosHandler::Initialize(
    RosNodeBase *node,
    std::shared_ptr<StdMsgAdapter> std_adapter,
    std::shared_ptr<NtripModule> ntrip) {

    m_node = node;
    m_std_adapter = std_adapter;
    m_ntrip = ntrip;

    if (m_topic_config.enabled) {
        m_bestnav_pub = CreatePublisher<rosmsg::BestNav>(node, m_topic_config.topic, 10);
        LGNSS_INFO(node, "BESTNAVH topic created: %s (%.1f Hz)",
                   m_topic_config.topic.c_str(), m_topic_config.freq);
    }

    if (m_bestpos_config.enabled) {
        m_bestpos_pub = CreatePublisher<rosmsg::BestPos>(node, m_bestpos_config.topic, 10);
        LGNSS_INFO(node, "BESTPOSH topic created: %s (follows BESTNAVH)",
                   m_bestpos_config.topic.c_str());
    }

    double period = FreqToPeriod(m_topic_config.freq);
    SetRequestMode(lingao::xrtk::RequestMode::OnTime, period);
}

bool BestNavHRosHandler::DecodeBinary(const lingao::xrtk::RawMessage &msg) {
    // BESTNAVH Payload 与 BESTNAV 结构一致
    if (msg.GetPayloadSize() < sizeof(lingao::xrtk::BESTNAVHPayload)) {
        return false;
    }

    const auto *payload =
        reinterpret_cast<const lingao::xrtk::BESTNAVHPayload *>(msg.GetPayload());
    const auto *header = msg.GetBinaryHeader();
    if (!header) {
        return false;
    }

    ++m_sequence;

    // === 发布 BESTNAV.msg（话题名 bestnavh） ===
    if (HasSubscribers(m_bestnav_pub)) {
        auto bestnav = rosmsg::BestNav();

        FillRosHeader(bestnav.header, m_node, m_topic_config.frame_id);
        FillGnssHeader(bestnav.gnss_header, header, "BESTNAVH", m_sequence);

        FillSolutionStatus(bestnav.sol_status, payload->p_sol_status);
        FillPosVelType(bestnav.pos_type, payload->pos_type);
        bestnav.lat = payload->lat;
        bestnav.lon = payload->lon;
        bestnav.hgt = payload->hgt;
        bestnav.undulation = payload->undulation;
        bestnav.datum_id = payload->datum_id;
        bestnav.lat_stdev = payload->lat_std;
        bestnav.lon_stdev = payload->lon_std;
        bestnav.hgt_stdev = payload->hgt_std;
        bestnav.stn_id = StnIdToString(payload->stn_id);
        bestnav.diff_age = payload->diff_age;
        bestnav.sol_age = payload->sol_age;
        bestnav.num_svs = payload->num_sats;
        bestnav.num_sol_svs = payload->num_sol_sats;

        FillSolutionStatus(bestnav.vel_sol_status, payload->v_sol_status);
        FillPosVelType(bestnav.vel_type, payload->vel_type);
        bestnav.hor_spd = payload->hor_spd;
        bestnav.trk_gnd = payload->trk_gnd;
        bestnav.vert_spd = payload->vert_spd;
        bestnav.hor_spd_stdev = payload->hor_spd_std;
        bestnav.vert_spd_stdev = payload->vert_spd_std;

        Publish(m_bestnav_pub, bestnav);
    }

    // === 发布 BESTPOS.msg（话题名 bestposh） ===
    if (HasSubscribers(m_bestpos_pub)) {
        auto bestpos = rosmsg::BestPos();

        FillRosHeader(bestpos.header, m_node, m_bestpos_config.frame_id);
        FillGnssHeader(bestpos.gnss_header, header, "BESTPOSH", m_sequence);

        FillSolutionStatus(bestpos.sol_status, payload->p_sol_status);
        FillPosVelType(bestpos.pos_type, payload->pos_type);
        bestpos.lat = payload->lat;
        bestpos.lon = payload->lon;
        bestpos.hgt = payload->hgt;
        bestpos.undulation = payload->undulation;
        bestpos.datum_id = payload->datum_id;
        bestpos.lat_stdev = payload->lat_std;
        bestpos.lon_stdev = payload->lon_std;
        bestpos.hgt_stdev = payload->hgt_std;
        bestpos.stn_id = StnIdToString(payload->stn_id);
        bestpos.diff_age = payload->diff_age;
        bestpos.sol_age = payload->sol_age;
        bestpos.num_svs = payload->num_sats;
        bestpos.num_sol_svs = payload->num_sol_sats;
        bestpos.num_sol_l1_svs = 0;
        bestpos.num_sol_multi_svs = 0;
        bestpos.reserved = 0;
        bestpos.ext_sol_stat.status = payload->ext_sol_stat;
        bestpos.galileo_beidou_sig_mask = payload->gal_bds3_mask;
        bestpos.gps_glonass_sig_mask = payload->gps_glo_bds2_mask;

        Publish(m_bestpos_pub, bestpos);
    }

    // === 更新标准消息 ===
    if (m_std_adapter) {
        m_std_adapter->UpdatePosition(
            payload->lat, payload->lon, payload->hgt,
            payload->undulation,
            payload->lat_std, payload->lon_std, payload->hgt_std,
            payload->p_sol_status, payload->pos_type,
            payload->num_sats, payload->num_sol_sats,
            payload->gal_bds3_mask, payload->gps_glo_bds2_mask,
            header->week, header->ms);

        m_std_adapter->UpdateVelocity(
            payload->hor_spd, payload->trk_gnd, payload->vert_spd,
            payload->vel_type);
    }

    if (m_ntrip) {
        m_ntrip->UpdatePosition(payload->lat, payload->lon);
    }

    return true;
}

}  // namespace lingao::gnss
