/**
 * @file message_conversions.hpp
 * @brief XRTK SDK 数据到 ROS 原始 GNSS 消息的无状态转换。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <cstdint>

#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/handlers/observation/ObsvMHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/beidou/Bd3EphHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/beidou/Bd3IonHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/beidou/Bd3UtcHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/beidou/BdsEphHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/beidou/BdsIonHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/beidou/BdsUtcHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/galileo/GalEphHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/galileo/GalIonHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/galileo/GalUtcHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/glonass/GloEphHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/gps/GpsEphHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/gps/GpsIonHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite/gps/GpsUtcHandler.hpp"
#include "lingao_xrtk_sdk/handlers/satellite_info/BestSatHandler.hpp"
#include "lingao_xrtk_sdk/unicore_structs.hpp"

namespace lingao::gnss {

void FillN4BinaryHeader(
    rosmsg::N4BinaryHeader &output,
    const lingao::xrtk::UnicoreBinaryHeader &input,
    const char *message_name,
    uint32_t sequence_number);

double ResolveCarrierFrequencyHz(
    uint8_t gnss_system,
    uint8_t signal_type,
    uint16_t system_frequency);

void FillRosMessage(const lingao::xrtk::ObsvMData &input, rosmsg::ObsvM &output);
void FillRosMessage(const lingao::xrtk::BestSatData &input, rosmsg::BestSat &output);
void FillRosMessage(const lingao::xrtk::GpsEphData &input, rosmsg::GpsEph &output);
void FillRosMessage(const lingao::xrtk::GloEphData &input, rosmsg::GloEph &output);
void FillRosMessage(const lingao::xrtk::BdsEphData &input, rosmsg::BdsEph &output);
void FillRosMessage(const lingao::xrtk::Bd3EphData &input, rosmsg::Bd3Eph &output);
void FillRosMessage(const lingao::xrtk::GalEphData &input, rosmsg::GalEph &output);
void FillRosMessage(const lingao::xrtk::GpsIonData &input, rosmsg::GpsIon &output);
void FillRosMessage(const lingao::xrtk::BdsIonData &input, rosmsg::BdsIon &output);
void FillRosMessage(const lingao::xrtk::Bd3IonData &input, rosmsg::Bd3Ion &output);
void FillRosMessage(const lingao::xrtk::GalIonData &input, rosmsg::GalIon &output);
void FillRosMessage(const lingao::xrtk::GpsUtcData &input, rosmsg::GpsUtc &output);
void FillRosMessage(const lingao::xrtk::BdsUtcData &input, rosmsg::BdsUtc &output);
void FillRosMessage(const lingao::xrtk::Bd3UtcData &input, rosmsg::Bd3Utc &output);
void FillRosMessage(const lingao::xrtk::GalUtcData &input, rosmsg::GalUtc &output);

}  // namespace lingao::gnss
