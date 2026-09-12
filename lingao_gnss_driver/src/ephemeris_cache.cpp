/**
 * @file ephemeris_cache.cpp
 * @brief 按卫星维护最新星历并发布组合快照。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/ephemeris_cache.hpp"

#include "lingao_gnss_driver/gnss_msg_utils.hpp"

namespace lingao::gnss {
namespace {

template <typename CacheT, typename ArrayT>
void AppendCacheValues(const CacheT &cache, ArrayT &output) {
    output.reserve(cache.size());
    for (const auto &entry : cache) {
        output.push_back(entry.second);
    }
}

}  // namespace

void EphemerisCache::Initialize(
    RosNodeBase *node,
    const std::string &topic,
    const std::string &frame_id) {
    m_node = node;
    m_frame_id = frame_id;
    m_publisher = CreateTransientLocalPublisher<rosmsg::EphemerisSnapshot>(
        node, topic, 1);
    LGNSS_INFO(node, "Ephemeris snapshot topic created: %s", topic.c_str());
}

void EphemerisCache::Update(const rosmsg::GpsEph &message) {
    UpdateAndPublish(m_gps, message.prn, message);
}

void EphemerisCache::Update(const rosmsg::GloEph &message) {
    UpdateAndPublish(m_glonass, message.slot, message);
}

void EphemerisCache::Update(const rosmsg::BdsEph &message) {
    UpdateAndPublish(m_bds2, message.prn, message);
}

void EphemerisCache::Update(const rosmsg::Bd3Eph &message) {
    UpdateAndPublish(
        m_bds3,
        std::make_pair(message.prn, message.frequency_type),
        message);
}

void EphemerisCache::Update(const rosmsg::GalEph &message) {
    UpdateAndPublish(m_galileo, message.satellite_id, message);
}

rosmsg::EphemerisSnapshot EphemerisCache::BuildSnapshotLocked() const {
    rosmsg::EphemerisSnapshot snapshot;
    FillRosHeader(snapshot.header, m_node, m_frame_id);
    AppendCacheValues(m_gps, snapshot.gps);
    AppendCacheValues(m_glonass, snapshot.glonass);
    AppendCacheValues(m_bds2, snapshot.bds2);
    AppendCacheValues(m_bds3, snapshot.bds3);
    AppendCacheValues(m_galileo, snapshot.galileo);
    return snapshot;
}

template <typename KeyT, typename MessageT>
void EphemerisCache::UpdateAndPublish(
    std::map<KeyT, MessageT> &cache,
    const KeyT &key,
    const MessageT &message) {
    rosmsg::EphemerisSnapshot snapshot;
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        cache[key] = message;
        snapshot = BuildSnapshotLocked();
    }
    Publish(m_publisher, snapshot);
}

}  // namespace lingao::gnss
