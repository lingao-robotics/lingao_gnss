/**
 * @file ntrip_module.cpp
 * @brief NTRIP 服务集成模块实现。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include "lingao_gnss_driver/ntrip_module.hpp"
#include "lingao_gnss_driver/ros_api.hpp"

#if defined(LINGAO_GNSS_ENABLE_NTRIP)
#include "lingao_ntrip_sdk/ntrip_config.hpp"
#include "lingao_ntrip_sdk/ntrip_receiver_manager.hpp"
#endif

namespace lingao::gnss {

NtripModule::NtripModule() = default;

NtripModule::~NtripModule() {
    Stop();
}

void NtripModule::Initialize(
    RosNodeBase *node,
    lingao::xrtk::XrtkDeviceManager *device) {

    m_node = node;
    m_device = device;

#if !defined(LINGAO_GNSS_ENABLE_NTRIP)
    m_enabled = false;
    LGNSS_INFO(node, "NTRIP support is disabled at build time");
    return;
#else
    // 从 ROS 参数读取 NTRIP 配置
    m_enabled = node->declare_parameter("ntrip.enabled", false);
    if (!m_enabled) {
        LGNSS_INFO(node, "NTRIP service is disabled");
        return;
    }

    lingao::ntrip::NtripConfig config;
    config.host = node->declare_parameter("ntrip.host", std::string(""));
    config.port = static_cast<uint16_t>(
        node->declare_parameter("ntrip.port", 8002));
    config.user = node->declare_parameter("ntrip.user", std::string(""));
    config.password = node->declare_parameter("ntrip.password", std::string(""));
    config.mountpoint = node->declare_parameter("ntrip.mountpoint", std::string(""));
    config.gga_report_interval_s = node->declare_parameter("ntrip.gga_interval", 1);

    // LGNSS_INFO(m_node, "[NTRIP] Usr: %s", config.user.c_str());
    // LGNSS_INFO(m_node, "[NTRIP] Pwd: %s", config.password.c_str());

    if (config.host.empty() || config.mountpoint.empty()) {
        LGNSS_WARN(node, "NTRIP config incomplete (empty host/mountpoint), skip start");
        m_enabled = false;
        return;
    }

    // 创建 NTRIP 管理器
    m_ntrip = std::make_unique<lingao::ntrip::NtripReceiverManager>(config);

    // 设置 RTCM 数据回调：转发到设备
    m_ntrip->SetRtcmCallback(
        [this](const uint8_t *data, size_t len) {
            if (m_device) {
                m_device->WriteRawData(data, len);
            }
        });

    // 设置状态回调
    m_ntrip->SetStateCallback(
        [this](lingao::ntrip::NtripState old_state,
               lingao::ntrip::NtripState new_state) {
            (void)old_state;
            (void)new_state;
            // LGNSS_INFO(m_node, "[NTRIP] state changed: %s -> %s",
            //            lingao::ntrip::NtripStateToString(old_state),
            //            lingao::ntrip::NtripStateToString(new_state));
        });

    // 设置日志回调
    m_ntrip->SetLogCallback(
        [this](lingao::ntrip::NtripReceiverManager::LogLevel level,
               const std::string &msg) {
            switch (level) {
                case lingao::ntrip::NtripReceiverManager::LogLevel::Debug:
                    LGNSS_DEBUG(m_node, "[NTRIP] %s", msg.c_str());
                    break;
                case lingao::ntrip::NtripReceiverManager::LogLevel::Info:
                    LGNSS_INFO(m_node, "[NTRIP] %s", msg.c_str());
                    break;
                case lingao::ntrip::NtripReceiverManager::LogLevel::Warn:
                    LGNSS_WARN(m_node, "[NTRIP] %s", msg.c_str());
                    break;
                case lingao::ntrip::NtripReceiverManager::LogLevel::Error:
                    LGNSS_ERROR(m_node, "[NTRIP] %s", msg.c_str());
                    break;
            }
        });

    // 启动连接
    if (!m_ntrip->Connect()) {
        LGNSS_ERROR(node, "Failed to start NTRIP service");
        m_enabled = false;
    }
#endif
}

void NtripModule::Stop() {
#if defined(LINGAO_GNSS_ENABLE_NTRIP)
    if (m_ntrip) {
        m_ntrip->Disconnect();
        m_ntrip.reset();
    }
#endif
    m_enabled = false;
}

void NtripModule::UpdatePosition(double lat, double lon) {
#if defined(LINGAO_GNSS_ENABLE_NTRIP)
    if (m_ntrip && m_enabled) {
        m_ntrip->SetLocation(lat, lon);
    }
#else
    (void)lat;
    (void)lon;
#endif
}

#if defined(LINGAO_GNSS_ENABLE_NTRIP)
void NtripModule::UpdateConfig(const lingao::ntrip::NtripConfig &config) {
    if (m_ntrip) {
        LGNSS_INFO(m_node, "NTRIP config hot-updated: %s:%d/%s",
                   config.host.c_str(), config.port, config.mountpoint.c_str());
        m_ntrip->UpdateConfig(config);
    }
}
#endif

}  // namespace lingao::gnss
