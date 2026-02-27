/**
 * @file ros_msgs.hpp
 * @brief ROS1/ROS2 消息类型别名。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#if defined(LINGAO_GNSS_USE_ROS2)

#include "gps_msgs/msg/gps_fix.hpp"
#include "gps_msgs/msg/gps_status.hpp"
#include "lingao_gnss_msgs/msg/best_extended_solution_status.hpp"
#include "lingao_gnss_msgs/msg/bestnav.hpp"
#include "lingao_gnss_msgs/msg/bestpos.hpp"
#include "lingao_gnss_msgs/msg/gnss_header.hpp"
#include "lingao_gnss_msgs/msg/heading.hpp"
#include "lingao_gnss_msgs/msg/position_or_velocity_type.hpp"
#include "lingao_gnss_msgs/msg/solution_status.hpp"
#include "std_msgs/msg/header.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

namespace lingao::gnss::rosmsg {
using Header = std_msgs::msg::Header;
using BestNav = lingao_gnss_msgs::msg::BESTNAV;
using BestPos = lingao_gnss_msgs::msg::BESTPOS;
using Heading = lingao_gnss_msgs::msg::HEADING;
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
#include <lingao_gnss_msgs/BESTNAV.h>
#include <lingao_gnss_msgs/BESTPOS.h>
#include <lingao_gnss_msgs/BestExtendedSolutionStatus.h>
#include <lingao_gnss_msgs/GnssHeader.h>
#include <lingao_gnss_msgs/HEADING.h>
#include <lingao_gnss_msgs/PositionOrVelocityType.h>
#include <lingao_gnss_msgs/SolutionStatus.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/NavSatStatus.h>
#include <std_msgs/Header.h>

namespace lingao::gnss::rosmsg {
using Header = std_msgs::Header;
using BestNav = lingao_gnss_msgs::BESTNAV;
using BestPos = lingao_gnss_msgs::BESTPOS;
using Heading = lingao_gnss_msgs::HEADING;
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
