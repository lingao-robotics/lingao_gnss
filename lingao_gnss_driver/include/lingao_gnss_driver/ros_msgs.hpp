/**
 * @file ros_msgs.hpp
 * @brief ROS1/ROS2 消息类型别名。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#if defined(LINGAO_GNSS_USE_ROS2)

#include "gps_msgs/msg/gps_fix.hpp"
#include "gps_msgs/msg/gps_status.hpp"
#include "lingao_gnss_msgs/msg/bd3_eph.hpp"
#include "lingao_gnss_msgs/msg/bd3_ion.hpp"
#include "lingao_gnss_msgs/msg/bd3_utc.hpp"
#include "lingao_gnss_msgs/msg/bdseph.hpp"
#include "lingao_gnss_msgs/msg/bdsion.hpp"
#include "lingao_gnss_msgs/msg/bdsutc.hpp"
#include "lingao_gnss_msgs/msg/best_extended_solution_status.hpp"
#include "lingao_gnss_msgs/msg/bestnav.hpp"
#include "lingao_gnss_msgs/msg/bestpos.hpp"
#include "lingao_gnss_msgs/msg/bestsat.hpp"
#include "lingao_gnss_msgs/msg/ephemeris_snapshot.hpp"
#include "lingao_gnss_msgs/msg/galeph.hpp"
#include "lingao_gnss_msgs/msg/galion.hpp"
#include "lingao_gnss_msgs/msg/galutc.hpp"
#include "lingao_gnss_msgs/msg/gloeph.hpp"
#include "lingao_gnss_msgs/msg/gpseph.hpp"
#include "lingao_gnss_msgs/msg/gpsion.hpp"
#include "lingao_gnss_msgs/msg/gpsutc.hpp"
#include "lingao_gnss_msgs/msg/gnss_header.hpp"
#include "lingao_gnss_msgs/msg/heading.hpp"
#include "lingao_gnss_msgs/msg/n4_binary_header.hpp"
#include "lingao_gnss_msgs/msg/obsvm.hpp"
#include "lingao_gnss_msgs/msg/obsvm_observation.hpp"
#include "lingao_gnss_msgs/msg/position_or_velocity_type.hpp"
#include "lingao_gnss_msgs/msg/solution_status.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

namespace lingao::gnss::rosmsg {
using Header = std_msgs::msg::Header;
using UInt8 = std_msgs::msg::UInt8;
using Bd3Eph = lingao_gnss_msgs::msg::BD3EPH;
using Bd3Ion = lingao_gnss_msgs::msg::BD3ION;
using Bd3Utc = lingao_gnss_msgs::msg::BD3UTC;
using BdsEph = lingao_gnss_msgs::msg::BDSEPH;
using BdsIon = lingao_gnss_msgs::msg::BDSION;
using BdsUtc = lingao_gnss_msgs::msg::BDSUTC;
using BestNav = lingao_gnss_msgs::msg::BESTNAV;
using BestPos = lingao_gnss_msgs::msg::BESTPOS;
using BestSat = lingao_gnss_msgs::msg::BESTSAT;
using EphemerisSnapshot = lingao_gnss_msgs::msg::EphemerisSnapshot;
using GalEph = lingao_gnss_msgs::msg::GALEPH;
using GalIon = lingao_gnss_msgs::msg::GALION;
using GalUtc = lingao_gnss_msgs::msg::GALUTC;
using GloEph = lingao_gnss_msgs::msg::GLOEPH;
using GpsEph = lingao_gnss_msgs::msg::GPSEPH;
using GpsIon = lingao_gnss_msgs::msg::GPSION;
using GpsUtc = lingao_gnss_msgs::msg::GPSUTC;
using Heading = lingao_gnss_msgs::msg::HEADING;
using N4BinaryHeader = lingao_gnss_msgs::msg::N4BinaryHeader;
using ObsvM = lingao_gnss_msgs::msg::OBSVM;
using ObsvMObservation = lingao_gnss_msgs::msg::OBSVMObservation;
using GnssHeader = lingao_gnss_msgs::msg::GnssHeader;
using SolutionStatus = lingao_gnss_msgs::msg::SolutionStatus;
using PosVelType = lingao_gnss_msgs::msg::PositionOrVelocityType;
using ExtSolStatus = lingao_gnss_msgs::msg::BestExtendedSolutionStatus;
using GPSFix = gps_msgs::msg::GPSFix;
using GPSStatus = gps_msgs::msg::GPSStatus;
using NavSatFix = sensor_msgs::msg::NavSatFix;
using NavSatStatus = sensor_msgs::msg::NavSatStatus;
}  // namespace lingao::gnss::rosmsg

#elif defined(LINGAO_GNSS_USE_ROS1)

#include <gps_common/GPSFix.h>
#include <gps_common/GPSStatus.h>
#include <lingao_gnss_msgs/BD3EPH.h>
#include <lingao_gnss_msgs/BD3ION.h>
#include <lingao_gnss_msgs/BD3UTC.h>
#include <lingao_gnss_msgs/BDSEPH.h>
#include <lingao_gnss_msgs/BDSION.h>
#include <lingao_gnss_msgs/BDSUTC.h>
#include <lingao_gnss_msgs/BESTNAV.h>
#include <lingao_gnss_msgs/BESTPOS.h>
#include <lingao_gnss_msgs/BESTSAT.h>
#include <lingao_gnss_msgs/BestExtendedSolutionStatus.h>
#include <lingao_gnss_msgs/EphemerisSnapshot.h>
#include <lingao_gnss_msgs/GALEPH.h>
#include <lingao_gnss_msgs/GALION.h>
#include <lingao_gnss_msgs/GALUTC.h>
#include <lingao_gnss_msgs/GLOEPH.h>
#include <lingao_gnss_msgs/GPSEPH.h>
#include <lingao_gnss_msgs/GPSION.h>
#include <lingao_gnss_msgs/GPSUTC.h>
#include <lingao_gnss_msgs/GnssHeader.h>
#include <lingao_gnss_msgs/HEADING.h>
#include <lingao_gnss_msgs/N4BinaryHeader.h>
#include <lingao_gnss_msgs/OBSVM.h>
#include <lingao_gnss_msgs/OBSVMObservation.h>
#include <lingao_gnss_msgs/PositionOrVelocityType.h>
#include <lingao_gnss_msgs/SolutionStatus.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/NavSatStatus.h>
#include <std_msgs/Header.h>
#include <std_msgs/UInt8.h>

namespace lingao::gnss::rosmsg {
using Header = std_msgs::Header;
using UInt8 = std_msgs::UInt8;
using Bd3Eph = lingao_gnss_msgs::BD3EPH;
using Bd3Ion = lingao_gnss_msgs::BD3ION;
using Bd3Utc = lingao_gnss_msgs::BD3UTC;
using BdsEph = lingao_gnss_msgs::BDSEPH;
using BdsIon = lingao_gnss_msgs::BDSION;
using BdsUtc = lingao_gnss_msgs::BDSUTC;
using BestNav = lingao_gnss_msgs::BESTNAV;
using BestPos = lingao_gnss_msgs::BESTPOS;
using BestSat = lingao_gnss_msgs::BESTSAT;
using EphemerisSnapshot = lingao_gnss_msgs::EphemerisSnapshot;
using GalEph = lingao_gnss_msgs::GALEPH;
using GalIon = lingao_gnss_msgs::GALION;
using GalUtc = lingao_gnss_msgs::GALUTC;
using GloEph = lingao_gnss_msgs::GLOEPH;
using GpsEph = lingao_gnss_msgs::GPSEPH;
using GpsIon = lingao_gnss_msgs::GPSION;
using GpsUtc = lingao_gnss_msgs::GPSUTC;
using Heading = lingao_gnss_msgs::HEADING;
using N4BinaryHeader = lingao_gnss_msgs::N4BinaryHeader;
using ObsvM = lingao_gnss_msgs::OBSVM;
using ObsvMObservation = lingao_gnss_msgs::OBSVMObservation;
using GnssHeader = lingao_gnss_msgs::GnssHeader;
using SolutionStatus = lingao_gnss_msgs::SolutionStatus;
using PosVelType = lingao_gnss_msgs::PositionOrVelocityType;
using ExtSolStatus = lingao_gnss_msgs::BestExtendedSolutionStatus;
using GPSFix = gps_common::GPSFix;
using GPSStatus = gps_common::GPSStatus;
using NavSatFix = sensor_msgs::NavSatFix;
using NavSatStatus = sensor_msgs::NavSatStatus;
}  // namespace lingao::gnss::rosmsg

#else
#error "Must define LINGAO_GNSS_USE_ROS2 or LINGAO_GNSS_USE_ROS1"
#endif
