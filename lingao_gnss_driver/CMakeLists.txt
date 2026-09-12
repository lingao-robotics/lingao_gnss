cmake_minimum_required(VERSION 3.14)
project(lingao_gnss_driver
    VERSION 1.0.0
    LANGUAGES CXX
    DESCRIPTION "LingAo GNSS RTK ROS1/ROS2 Driver"
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 让安装后的可执行文件保留外部依赖库的搜索路径（例如 SDK release 目录）
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)

# =============================================================================
# ROS 版本选择（默认按 ROS_VERSION 环境变量）
# =============================================================================
set(LINGAO_GNSS_DEFAULT_USE_ROS2 ON)
set(LINGAO_GNSS_DEFAULT_USE_ROS1 OFF)
if(DEFINED ENV{ROS_VERSION})
    if("$ENV{ROS_VERSION}" STREQUAL "1")
        set(LINGAO_GNSS_DEFAULT_USE_ROS2 OFF)
        set(LINGAO_GNSS_DEFAULT_USE_ROS1 ON)
    elseif("$ENV{ROS_VERSION}" STREQUAL "2")
        set(LINGAO_GNSS_DEFAULT_USE_ROS2 ON)
        set(LINGAO_GNSS_DEFAULT_USE_ROS1 OFF)
    endif()
endif()

option(LINGAO_GNSS_USE_ROS2 "使用 ROS2 (ament_cmake)" ${LINGAO_GNSS_DEFAULT_USE_ROS2})
option(LINGAO_GNSS_USE_ROS1 "使用 ROS1 (catkin)" ${LINGAO_GNSS_DEFAULT_USE_ROS1})

if(LINGAO_GNSS_USE_ROS1 AND LINGAO_GNSS_USE_ROS2)
    message(FATAL_ERROR "LINGAO_GNSS_USE_ROS1 与 LINGAO_GNSS_USE_ROS2 不能同时开启")
endif()

if(NOT LINGAO_GNSS_USE_ROS1 AND NOT LINGAO_GNSS_USE_ROS2)
    message(FATAL_ERROR "必须开启 LINGAO_GNSS_USE_ROS1 或 LINGAO_GNSS_USE_ROS2")
endif()

# =============================================================================
# SDK 查找策略：本地优先 → Git 预编译/源码回退（混合保守）
# =============================================================================
option(LINGAO_GNSS_ENABLE_NTRIP "启用 NTRIP 模块与 SDK 依赖" ON)
option(LINGAO_GNSS_ALLOW_GIT_FETCH "允许从 Git 拉取 SDK" ON)
set(LINGAO_XRTK_SDK_ROOT "" CACHE PATH "XRTK SDK 根目录（可选，优先于自动探测）")
set(LINGAO_NTRIP_SDK_ROOT "" CACHE PATH "NTRIP SDK 根目录（可选，优先于自动探测）")

set(LINGAO_XRTK_SDK_GIT_URL  "https://github.com/lingao-robotics/lingao_xrtk_sdk.git" CACHE STRING "XRTK SDK Git 地址")
set(LINGAO_XRTK_SDK_GIT_TAG  "main" CACHE STRING "XRTK SDK Git Tag/Branch")
set(LINGAO_NTRIP_SDK_GIT_URL "https://github.com/lingao-robotics/lingao_ntrip_sdk.git" CACHE STRING "NTRIP SDK Git 地址")
set(LINGAO_NTRIP_SDK_GIT_TAG "main" CACHE STRING "NTRIP SDK Git Tag/Branch")

# --- SDK 策略模块（显式路径/环境变量 + 版本目录探测 + Git 回退） ---
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake_modules")
include(XrtkSdkStrategy)
include(NtripSdkStrategy)
lingao_prepare_xrtk_sdk()
if(LINGAO_GNSS_ENABLE_NTRIP)
    lingao_prepare_ntrip_sdk()
else()
    message(STATUS "[lingao_gnss_driver] NTRIP disabled: skip lingao_ntrip_sdk resolving")
endif()

# =============================================================================
# ROS 依赖
# =============================================================================
if(LINGAO_GNSS_USE_ROS2)
    find_package(ament_cmake REQUIRED)
    find_package(rclcpp REQUIRED)
    find_package(std_msgs REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(gps_msgs REQUIRED)
    find_package(lingao_gnss_msgs REQUIRED)

    add_compile_definitions(LINGAO_GNSS_USE_ROS2)
else()
    find_package(catkin REQUIRED COMPONENTS
        roscpp
        std_msgs
        sensor_msgs
        gps_common
        lingao_gnss_msgs
    )

    catkin_package(
        CATKIN_DEPENDS
            roscpp
            std_msgs
            sensor_msgs
            gps_common
            lingao_gnss_msgs
    )

    add_compile_definitions(LINGAO_GNSS_USE_ROS1)
endif()

# =============================================================================
# 驱动可执行文件
# =============================================================================
set(DRIVER_SOURCES
    src/gnss_driver_node.cpp
    src/ephemeris_cache.cpp
    src/message_conversions.cpp
    src/handlers/bestnav_ros_handler.cpp
    src/handlers/bestnavh_ros_handler.cpp
    src/handlers/heading_ros_handler.cpp
    src/handlers/obsvm_ros_handler.cpp
    src/std_msg_adapter.cpp
    src/ntrip_module.cpp
)

add_executable(gnss_driver_node ${DRIVER_SOURCES})

target_include_directories(gnss_driver_node
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(LINGAO_GNSS_USE_ROS1)
    target_include_directories(gnss_driver_node PRIVATE ${catkin_INCLUDE_DIRS})
    add_dependencies(gnss_driver_node ${catkin_EXPORTED_TARGETS})
endif()

if(LINGAO_GNSS_ENABLE_NTRIP)
    target_compile_definitions(gnss_driver_node PRIVATE LINGAO_GNSS_ENABLE_NTRIP)
endif()

if(LINGAO_GNSS_USE_ROS2)
    # ament_target_dependencies 使用 plain 签名，SDK 也用 plain 保持一致
    ament_target_dependencies(gnss_driver_node
        rclcpp
        std_msgs
        sensor_msgs
        gps_msgs
        lingao_gnss_msgs
    )
endif()

lingao_resolve_xrtk_link_target(LINGAO_XRTK_LINK_TARGET)
target_link_libraries(gnss_driver_node ${LINGAO_XRTK_LINK_TARGET})

if(LINGAO_GNSS_ENABLE_NTRIP)
    lingao_resolve_ntrip_link_target(LINGAO_NTRIP_LINK_TARGET)
    target_link_libraries(gnss_driver_node ${LINGAO_NTRIP_LINK_TARGET})
endif()

if(LINGAO_GNSS_USE_ROS1)
    target_link_libraries(gnss_driver_node ${catkin_LIBRARIES})
endif()

target_compile_options(gnss_driver_node PRIVATE
    -Wall -Wextra -Wpedantic
)

# =============================================================================
# 测试
# =============================================================================
if(BUILD_TESTING)
    if(LINGAO_GNSS_USE_ROS2)
        find_package(ament_cmake_gtest REQUIRED)
        ament_add_gtest(gnss_message_conversions_test
            test/gnss_message_conversions_test.cpp
            src/ephemeris_cache.cpp
            src/message_conversions.cpp
            src/handlers/obsvm_ros_handler.cpp
        )
        if(TARGET gnss_message_conversions_test)
            target_include_directories(gnss_message_conversions_test PRIVATE
                ${CMAKE_CURRENT_SOURCE_DIR}/include
            )
            ament_target_dependencies(gnss_message_conversions_test
                rclcpp
                std_msgs
                sensor_msgs
                gps_msgs
                lingao_gnss_msgs
            )
            target_link_libraries(gnss_message_conversions_test ${LINGAO_XRTK_LINK_TARGET})
        endif()
    else()
        catkin_add_gtest(gnss_message_conversions_test
            test/gnss_message_conversions_test.cpp
            src/ephemeris_cache.cpp
            src/message_conversions.cpp
            src/handlers/obsvm_ros_handler.cpp
        )
        if(TARGET gnss_message_conversions_test)
            target_include_directories(gnss_message_conversions_test PRIVATE
                ${CMAKE_CURRENT_SOURCE_DIR}/include
                ${catkin_INCLUDE_DIRS}
            )
            add_dependencies(gnss_message_conversions_test ${catkin_EXPORTED_TARGETS})
            target_link_libraries(gnss_message_conversions_test
                ${LINGAO_XRTK_LINK_TARGET}
                ${catkin_LIBRARIES}
            )
        endif()
    endif()
endif()

# =============================================================================
# 安装
# =============================================================================
if(LINGAO_GNSS_USE_ROS2)
    install(TARGETS gnss_driver_node
        DESTINATION lib/${PROJECT_NAME}
    )

    install(DIRECTORY config/
        DESTINATION share/${PROJECT_NAME}/config
    )

    install(DIRECTORY launch/
        DESTINATION share/${PROJECT_NAME}/launch
    )

    ament_package()
else()
    install(TARGETS gnss_driver_node
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
    )

    install(DIRECTORY config/
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
    )

    install(FILES
        launch/gnss_driver_ros1.launch
        launch/gnss_raw_data_ros1.launch
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
    )
endif()
