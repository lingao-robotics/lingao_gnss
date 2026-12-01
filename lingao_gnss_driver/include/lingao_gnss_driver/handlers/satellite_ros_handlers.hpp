/**
 * @file satellite_ros_handlers.hpp
 * @brief N4 卫星使用信息、星历、电离层和 UTC ROS Handler 类型。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include "lingao_gnss_driver/handlers/on_changed_ros_handler.hpp"
#include "lingao_gnss_driver/handlers/on_time_ros_handler.hpp"

namespace lingao::gnss {

using BestSatRosHandler = OnTimeRosHandler<lingao::xrtk::BestSatHandler, rosmsg::BestSat>;

using GpsEphRosHandler = OnChangedRosHandler<
    lingao::xrtk::GpsEphHandler, rosmsg::GpsEph, 256>;
using GloEphRosHandler = OnChangedRosHandler<
    lingao::xrtk::GloEphHandler, rosmsg::GloEph, 256>;
using BdsEphRosHandler = OnChangedRosHandler<
    lingao::xrtk::BdsEphHandler, rosmsg::BdsEph, 256>;
using Bd3EphRosHandler = OnChangedRosHandler<
    lingao::xrtk::Bd3EphHandler, rosmsg::Bd3Eph, 256>;
using GalEphRosHandler = OnChangedRosHandler<
    lingao::xrtk::GalEphHandler, rosmsg::GalEph, 256>;

using GpsIonRosHandler = OnChangedRosHandler<
    lingao::xrtk::GpsIonHandler, rosmsg::GpsIon, 1>;
using BdsIonRosHandler = OnChangedRosHandler<
    lingao::xrtk::BdsIonHandler, rosmsg::BdsIon, 1>;
using Bd3IonRosHandler = OnChangedRosHandler<
    lingao::xrtk::Bd3IonHandler, rosmsg::Bd3Ion, 1>;
using GalIonRosHandler = OnChangedRosHandler<
    lingao::xrtk::GalIonHandler, rosmsg::GalIon, 1>;

using GpsUtcRosHandler = OnChangedRosHandler<
    lingao::xrtk::GpsUtcHandler, rosmsg::GpsUtc, 1>;
using BdsUtcRosHandler = OnChangedRosHandler<
    lingao::xrtk::BdsUtcHandler, rosmsg::BdsUtc, 1>;
using Bd3UtcRosHandler = OnChangedRosHandler<
    lingao::xrtk::Bd3UtcHandler, rosmsg::Bd3Utc, 1>;
using GalUtcRosHandler = OnChangedRosHandler<
    lingao::xrtk::GalUtcHandler, rosmsg::GalUtc, 1>;

}  // namespace lingao::gnss
