/**
 * @file obsvm_ros_handler.hpp
 * @brief OBSVM (ID:12) ROS Handler。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include "lingao_gnss_driver/handlers/on_time_ros_handler.hpp"

namespace lingao::gnss {

using ObsvMRosHandler = OnTimeRosHandler<lingao::xrtk::ObsvMHandler, rosmsg::ObsvM>;

}  // namespace lingao::gnss
