/**
 * @file std_msg_adapter.cpp
 * @brief 标准消息适配器实现 — GPSFix / NavSatFix 合成与发布。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/std_msg_adapter.hpp"
#include "lingao_gnss_driver/ros_api.hpp"

#include <cmath>

namespace lingao::gnss {

void StdMsgAdapter::Initialize(
    RosNodeBase *node,
    const TopicConfig &gpsfix_config,
    const TopicConfig &navsatfix_config) {

    m_node = node;
    m_gpsfix_config = gpsfix_config;
    m_navsatfix_config = navsatfix_config;

    if (m_gpsfix_config.enabled) {
        m_gpsfix_pub = CreatePublisher<rosmsg::GPSFix>(node, m_gpsfix_config.topic, 10);
        LGNSS_INFO(node, "GPSFix topic created: %s", m_gpsfix_config.topic.c_str());
    }

    if (m_navsatfix_config.enabled) {
        m_navsatfix_pub = CreatePublisher<rosmsg::NavSatFix>(node, m_navsatfix_config.topic, 10);
        LGNSS_INFO(node, "NavSatFix topic created: %s", m_navsatfix_config.topic.c_str());
    }
}

void StdMsgAdapter::UpdatePosition(
    double lat, double lon, double hgt,
    float undulation,
    float lat_std, float lon_std, float hgt_std,
    uint32_t sol_status, uint32_t pos_type,
    uint8_t num_svs, uint8_t num_sol_svs,
    uint8_t gal_bds_mask, uint8_t gps_glo_mask,
    uint16_t gps_week, uint32_t gps_ms) {

    m_pos.lat = lat;
    m_pos.lon = lon;
    m_pos.hgt = hgt;
    m_pos.undulation = undulation;
    m_pos.lat_std = lat_std;
    m_pos.lon_std = lon_std;
    m_pos.hgt_std = hgt_std;
    m_pos.sol_status = sol_status;
    m_pos.pos_type = pos_type;
    m_pos.num_svs = num_svs;
    m_pos.num_sol_svs = num_sol_svs;
    m_pos.gal_bds_mask = gal_bds_mask;
    m_pos.gps_glo_mask = gps_glo_mask;
    m_pos.gps_week = gps_week;
    m_pos.gps_ms = gps_ms;
    m_pos.valid = true;

    // 每次位置更新都尝试发布
    Publish();
}

void StdMsgAdapter::UpdateVelocity(
    double hor_spd, double trk_gnd, double vert_spd,
    uint32_t vel_type) {

    m_vel.hor_spd = hor_spd;
    m_vel.trk_gnd = trk_gnd;
    m_vel.vert_spd = vert_spd;
    m_vel.vel_type = vel_type;
    m_vel.valid = true;
}

void StdMsgAdapter::Publish() {
    if (!m_pos.valid) return;

    // === GPSFix ===
    if (HasSubscribers(m_gpsfix_pub)) {
        auto gpsfix = rosmsg::GPSFix();

        gpsfix.header.stamp = m_node->now();
        gpsfix.header.frame_id = m_gpsfix_config.frame_id;

        gpsfix.latitude = m_pos.lat;
        gpsfix.longitude = m_pos.lon;
        gpsfix.altitude = m_pos.hgt;

        // 协方差（对角）
        gpsfix.position_covariance[0] = std::pow(m_pos.lon_std, 2);
        gpsfix.position_covariance[4] = std::pow(m_pos.lat_std, 2);
        gpsfix.position_covariance[8] = std::pow(m_pos.hgt_std, 2);
        gpsfix.position_covariance_type =
            rosmsg::GPSFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;

        // 误差
        gpsfix.err_horz = 2.0 * std::sqrt(
            std::pow(m_pos.lat_std, 2) + std::pow(m_pos.lon_std, 2));
        gpsfix.err_vert = 2.0 * m_pos.hgt_std;
        gpsfix.err = 0.833 * (m_pos.lat_std + m_pos.lon_std + m_pos.hgt_std);

        // GPS 时间
        gpsfix.time = GpsTimeToSeconds(m_pos.gps_week, m_pos.gps_ms);

        // 卫星
        gpsfix.status.satellites_visible = m_pos.num_svs;
        gpsfix.status.satellites_used = m_pos.num_sol_svs;
        gpsfix.status.status = ToGpsStatus(m_pos.pos_type);
        gpsfix.status.position_source = rosmsg::GPSStatus::SOURCE_GPS;

        // 速度
        if (m_vel.valid) {
            gpsfix.track = m_vel.trk_gnd;
            gpsfix.speed = m_vel.hor_spd;
            gpsfix.climb = m_vel.vert_spd;
            gpsfix.status.motion_source = rosmsg::GPSStatus::SOURCE_DOPPLER;
        }

        lingao::gnss::Publish(m_gpsfix_pub, gpsfix);
    }

    // === NavSatFix ===
    if (HasSubscribers(m_navsatfix_pub)) {
        auto nsf = rosmsg::NavSatFix();

        nsf.header.stamp = m_node->now();
        nsf.header.frame_id = m_navsatfix_config.frame_id;

        nsf.latitude = m_pos.lat;
        nsf.longitude = m_pos.lon;
        // NavSatFix 使用椭球高（hgt + undulation）
        nsf.altitude = m_pos.hgt + m_pos.undulation;

        nsf.position_covariance[0] = std::pow(m_pos.lon_std, 2);
        nsf.position_covariance[4] = std::pow(m_pos.lat_std, 2);
        nsf.position_covariance[8] = std::pow(m_pos.hgt_std, 2);
        nsf.position_covariance_type =
            rosmsg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;

        int16_t gps_status = ToGpsStatus(m_pos.pos_type);
        nsf.status.status = ToNavSatStatus(gps_status);
        nsf.status.service = ToNavSatService(m_pos.gal_bds_mask, m_pos.gps_glo_mask);

        lingao::gnss::Publish(m_navsatfix_pub, nsf);
    }
}

double StdMsgAdapter::GpsTimeToSeconds(uint16_t week, uint32_t ms) {
    constexpr double kSecondsPerWeek = 604800.0;
    return week * kSecondsPerWeek + ms / 1000.0;
}

int16_t StdMsgAdapter::ToGpsStatus(uint32_t pos_type) const {
    using PVT = rosmsg::PosVelType;
    using GS = rosmsg::GPSStatus;
#if defined(LINGAO_GNSS_USE_ROS1)
    constexpr int16_t kStatusRtkFix = GS::STATUS_GBAS_FIX;
    constexpr int16_t kStatusRtkFloat = GS::STATUS_DGPS_FIX;
#else
    constexpr int16_t kStatusRtkFix = GS::STATUS_RTK_FIX;
    constexpr int16_t kStatusRtkFloat = GS::STATUS_RTK_FLOAT;
#endif

    switch (pos_type) {
        case PVT::L1_INT:
        case PVT::WIDE_INT:
        case PVT::NARROW_INT:
        case PVT::RTK_DIRECT_INS:
        case PVT::INS_RTKFIXED:
            return kStatusRtkFix;

        case PVT::L1_FLOAT:
        case PVT::NARROW_FLOAT:
        case PVT::INS_RTKFLOAT:
            return kStatusRtkFloat;

        case PVT::PSRDIFF:
        case PVT::INS_PSRDIFF:
            return GS::STATUS_DGPS_FIX;

        case PVT::WAAS:
            return GS::STATUS_WAAS_FIX;

        case PVT::INS_SBAS:
        case PVT::PPP_CONVERGING:
        case PVT::PPP:
        case PVT::INS_PPP_CONVERGING:
        case PVT::INS_PPP:
        case PVT::PPP_BASIC_CONVERGING:
        case PVT::PPP_BASIC:
        case PVT::INS_PPP_BASIC_CONVERGING:
        case PVT::INS_PPP_BASIC:
            return GS::STATUS_SBAS_FIX;

        case PVT::SINGLE:
        case PVT::INS_PSRSP:
        case PVT::FIXEDPOS:
        case PVT::FIXEDHEIGHT:
        case PVT::DOPPLER_VELOCITY:
        case PVT::PROPAGATED:
        case PVT::OPERATIONAL:
        case PVT::WARNING:
        case PVT::OUT_OF_BOUNDS:
            return GS::STATUS_FIX;

        case PVT::NONE:
        default:
            return GS::STATUS_NO_FIX;
    }
}

int8_t StdMsgAdapter::ToNavSatStatus(int16_t gps_status) const {
    using GS = rosmsg::GPSStatus;
    using NS = rosmsg::NavSatStatus;

    switch (gps_status) {
        case GS::STATUS_NO_FIX:
            return NS::STATUS_NO_FIX;
        case GS::STATUS_FIX:
            return NS::STATUS_FIX;
        case GS::STATUS_SBAS_FIX:
        case GS::STATUS_WAAS_FIX:
            return NS::STATUS_SBAS_FIX;
        case GS::STATUS_DGPS_FIX:
        case GS::STATUS_GBAS_FIX:
        default:
            return NS::STATUS_GBAS_FIX;
    }
}

uint16_t StdMsgAdapter::ToNavSatService(
    uint8_t gal_bds_mask, uint8_t gps_glo_mask) const {
    using NS = rosmsg::NavSatStatus;
    uint16_t service = 0;

    if (gps_glo_mask & 0x07) service |= NS::SERVICE_GPS;
    if (gps_glo_mask & 0x70) service |= NS::SERVICE_GLONASS;
    if (gal_bds_mask & 0x0F) service |= NS::SERVICE_GALILEO;
    if (gal_bds_mask & 0x70) service |= NS::SERVICE_COMPASS;

    return service;
}

}  // namespace lingao::gnss
