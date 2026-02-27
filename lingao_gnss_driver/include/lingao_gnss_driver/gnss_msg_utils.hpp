/**
 * @file gnss_msg_utils.hpp
 * @brief GNSS 消息构建工具函数，从 SDK 数据填充 ROS 消息字段。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <cstring>
#include <string>

#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/raw_message.hpp"
#include "lingao_xrtk_sdk/unicore_structs.hpp"

namespace lingao::gnss {

/**
 * @brief 从 SDK BinaryHeader 填充 ROS GnssHeader。
 */
inline void FillGnssHeader(
    rosmsg::GnssHeader &gnss_hdr,
    const lingao::xrtk::UnicoreBinaryHeader *sdk_hdr,
    const std::string &message_name,
    uint32_t sequence_number) {

    gnss_hdr.message_name = message_name;
    gnss_hdr.message_id = sdk_hdr->message_id;
    gnss_hdr.message_type = rosmsg::GnssHeader::MSGTYPE_LOG;
    gnss_hdr.sequence_number = sequence_number;
    gnss_hdr.time_status = sdk_hdr->time_status;
    gnss_hdr.gps_week_number = sdk_hdr->week;
    gnss_hdr.gps_week_milliseconds = sdk_hdr->ms;
    gnss_hdr.receiver_status = 0;
    gnss_hdr.idle_time = static_cast<float>(sdk_hdr->cpu_idle);
}

/**
 * @brief 填充 ROS std_msgs::Header（时间戳 + frame_id）。
 */
inline void FillRosHeader(
    rosmsg::Header &header,
    RosNodeBase *node,
    const std::string &frame_id) {

    header.stamp = node->now();
    header.frame_id = frame_id;
}

/**
 * @brief 填充 SolutionStatus 消息。
 */
inline void FillSolutionStatus(
    rosmsg::SolutionStatus &sol_status,
    uint32_t status_value) {

    sol_status.status = status_value;
}

/**
 * @brief 填充 PositionOrVelocityType 消息。
 */
inline void FillPosVelType(
    rosmsg::PosVelType &pos_type,
    uint32_t type_value) {

    pos_type.type = type_value;
}

/**
 * @brief char[4] 转 std::string（自动截断 null）。
 */
inline std::string StnIdToString(const char stn_id[4]) {
    // 安全转换，处理无 null 结尾的情况
    return std::string(stn_id, strnlen(stn_id, 4));
}

}  // namespace lingao::gnss
