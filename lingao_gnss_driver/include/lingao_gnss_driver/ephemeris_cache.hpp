/**
 * @file ephemeris_cache.hpp
 * @brief 按卫星维护最新星历并发布组合快照。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <utility>

#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"

namespace lingao::gnss {

class EphemerisCache {
public:
    void Initialize(
        RosNodeBase *node,
        const std::string &topic,
        const std::string &frame_id);

    void Update(const rosmsg::GpsEph &message);
    void Update(const rosmsg::GloEph &message);
    void Update(const rosmsg::BdsEph &message);
    void Update(const rosmsg::Bd3Eph &message);
    void Update(const rosmsg::GalEph &message);

private:
    rosmsg::EphemerisSnapshot BuildSnapshotLocked() const;

    template <typename KeyT, typename MessageT>
    void UpdateAndPublish(
        std::map<KeyT, MessageT> &cache,
        const KeyT &key,
        const MessageT &message);

    RosNodeBase *m_node = nullptr;
    std::string m_frame_id;
    RosPublisher<rosmsg::EphemerisSnapshot> m_publisher;
    mutable std::mutex m_mutex;
    std::map<uint32_t, rosmsg::GpsEph> m_gps;
    std::map<uint16_t, rosmsg::GloEph> m_glonass;
    std::map<uint32_t, rosmsg::BdsEph> m_bds2;
    std::map<std::pair<uint8_t, uint32_t>, rosmsg::Bd3Eph> m_bds3;
    std::map<uint32_t, rosmsg::GalEph> m_galileo;
};

}  // namespace lingao::gnss
