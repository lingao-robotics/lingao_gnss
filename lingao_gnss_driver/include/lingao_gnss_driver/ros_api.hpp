/**
 * @file ros_api.hpp
 * @brief ROS 版本兼容编译开关。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 *
 * 通过 CMake 定义的宏选择 ROS1 或 ROS2 实现：
 *   - LINGAO_GNSS_USE_ROS2 → ros_api_ros2.hpp
 *   - LINGAO_GNSS_USE_ROS1 → ros_api_ros1.hpp
 */

#pragma once

#if defined(LINGAO_GNSS_USE_ROS2)
#include "lingao_gnss_driver/ros_api_ros2.hpp"
#elif defined(LINGAO_GNSS_USE_ROS1)
#include "lingao_gnss_driver/ros_api_ros1.hpp"
#else
#error "Must define LINGAO_GNSS_USE_ROS2 or LINGAO_GNSS_USE_ROS1"
#endif
