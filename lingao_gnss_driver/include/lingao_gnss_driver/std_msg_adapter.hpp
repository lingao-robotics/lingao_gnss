/**
 * @file std_msg_adapter.hpp
 * @brief 标准 ROS 消息适配器 — 合成 GPSFix / NavSatFix。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <cstdint>
#include <memory>
#include <mutex>

#include "lingao_gnss_driver/handlers/ros_handler_base.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"

namespace lingao::gnss {

/**
 * @brief 聚合各 Handler 数据，合成并发布 GPSFix / NavSatFix。
 */
class StdMsgAdapter {
public:
    /**
     * @brief 初始化适配器，创建发布器。
     */
    void Initialize(RosNodeBase *node,
                    const TopicConfig &gpsfix_config,
                    const TopicConfig &navsatfix_config);

    /**
     * @brief 更新位置数据（由 BestNav/BestNavH Handler 调用）。
     */
    void UpdatePosition(
        double lat, double lon, double hgt,
        float undulation,
        float lat_std, float lon_std, float hgt_std,
        uint32_t sol_status, uint32_t pos_type,
        uint8_t num_svs, uint8_t num_sol_svs,
        uint8_t gal_bds_mask, uint8_t gps_glo_mask,
        uint16_t gps_week, uint32_t gps_ms);

    /**
     * @brief 更新速度数据。
     */
    void UpdateVelocity(
        double hor_spd, double trk_gnd, double vert_spd,
        uint32_t vel_type);

private:
    RosNodeBase *m_node = nullptr;

    RosPublisher<rosmsg::GPSFix> m_gpsfix_pub;
    RosPublisher<rosmsg::NavSatFix> m_navsatfix_pub;

    TopicConfig m_gpsfix_config;
    TopicConfig m_navsatfix_config;

    /// 缓存最新数据
    struct PositionData {
        double lat = 0, lon = 0, hgt = 0;
        float undulation = 0;
        float lat_std = 0, lon_std = 0, hgt_std = 0;
        uint32_t sol_status = 0, pos_type = 0;
        uint8_t num_svs = 0, num_sol_svs = 0;
        uint8_t gal_bds_mask = 0, gps_glo_mask = 0;
        uint16_t gps_week = 0;
        uint32_t gps_ms = 0;
        bool valid = false;
    } m_pos;

    struct VelocityData {
        double hor_spd = 0, trk_gnd = 0, vert_spd = 0;
        uint32_t vel_type = 0;
        bool valid = false;
    } m_vel;

    /// 发布 GPSFix 和 NavSatFix
    void Publish();

    /// 将解算类型转为 GPSStatus
    int16_t ToGpsStatus(uint32_t pos_type) const;

    /// GPSStatus → NavSatStatus
    int8_t ToNavSatStatus(int16_t gps_status) const;

    /// NavSatFix service 标志
    uint16_t ToNavSatService(uint8_t gal_bds_mask, uint8_t gps_glo_mask) const;

    /// GPS 时间转秒
    static double GpsTimeToSeconds(uint16_t week, uint32_t ms);
};

}  // namespace lingao::gnss
