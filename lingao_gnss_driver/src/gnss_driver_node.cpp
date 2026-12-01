/**
 * @file gnss_driver_node.cpp
 * @brief LingAo GNSS ROS1/ROS2 驱动主节点。
 *
 * 负责：
 *   1. 加载 YAML 消息话题配置
 *   2. 连接 XRTK 设备
 *   3. 初始化并加载 ROS Handler
 *   4. 启动 NTRIP 模块
 *
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#include <memory>
#include <string>
#include <utility>
#include <vector>
#include <clocale>

#include "lingao_gnss_driver/ephemeris_cache.hpp"
#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/handlers/bestnav_ros_handler.hpp"
#include "lingao_gnss_driver/handlers/bestnavh_ros_handler.hpp"
#include "lingao_gnss_driver/handlers/heading_ros_handler.hpp"
#include "lingao_gnss_driver/handlers/obsvm_ros_handler.hpp"
#include "lingao_gnss_driver/handlers/satellite_ros_handlers.hpp"
#include "lingao_gnss_driver/std_msg_adapter.hpp"
#include "lingao_gnss_driver/ntrip_module.hpp"

#include "lingao_xrtk_sdk/xrtk_device_manager.hpp"
#include "lingao_xrtk_sdk/transport_config.hpp"

#if defined(LINGAO_GNSS_USE_ROS2)
#include <rclcpp/rclcpp.hpp>
#endif

namespace lingao::gnss {

/**
 * @brief GNSS 驱动主节点。
 */
class GnssDriverNode : public RosNodeBase {
public:
#if defined(LINGAO_GNSS_USE_ROS2)
    explicit GnssDriverNode(const rclcpp::NodeOptions &options)
        : RosNodeBase("gnss_driver_node", options) {
#else
    GnssDriverNode()
        : RosNodeBase("gnss_driver_node") {
#endif

        LGNSS_INFO(this, "===== LingAo GNSS Driver Started =====");

        // 1. 读取设备参数
        auto transport_config = LoadTransportConfig();

        // 2. 创建设备管理器
        m_device = std::make_unique<lingao::xrtk::XrtkDeviceManager>(transport_config);

        // 设置状态回调
        m_device->SetStateCallback(
            [this](lingao::xrtk::DeviceState from, lingao::xrtk::DeviceState to) {
                LGNSS_INFO(this, "Device state: %s -> %s",
                           lingao::xrtk::DeviceStateToString(from),
                           lingao::xrtk::DeviceStateToString(to));
            });

        m_device->SetErrorCallback(
            [this](lingao::xrtk::ErrorCode code, const std::string &desc) {
                LGNSS_ERROR(this, "Device error: [%s] %s",
                            lingao::xrtk::ErrorCodeToString(code), desc.c_str());
            });

        // 3. 创建标准消息适配器
        m_std_adapter = std::make_shared<StdMsgAdapter>();
        auto gpsfix_config = LoadTopicConfig("GPSFix", "gps", "gnss");
        auto navsatfix_config = LoadTopicConfig("NavSatFix", "fix", "gnss");
        m_std_adapter->Initialize(this, gpsfix_config, navsatfix_config);

        // 4. 创建 NTRIP 模块
        m_ntrip = std::make_shared<NtripModule>();

        // 5. 创建并初始化 Handler
        InitializeHandlers();

        // 6. 连接设备
        LGNSS_INFO(this, "Connecting to GNSS device...");
        if (m_device->Connect()) {
            LGNSS_INFO(this, "Device connected: %s (SN: %s)",
                       m_device->GetDeviceInfo().model.c_str(),
                       m_device->GetDeviceInfo().serial_number.c_str());

            // 7. 加载 Handler 到设备
            for (auto &handler : m_handlers) {
                if (m_device->LoadHandler(handler)) {
                    LGNSS_INFO(this, "Handler loaded: %s (ID:%d, %.1fs)",
                               handler->GetMessageName().c_str(),
                               handler->GetMessageId(),
                               handler->GetRequestPeriod());
                } else {
                    LGNSS_WARN(this, "Failed to load handler: %s",
                               handler->GetMessageName().c_str());
                }
            }

            if (m_ephemeris_cache) {
                QueryCurrentEphemerides();
            }

            // 8. 启动 NTRIP
            m_ntrip->Initialize(this, m_device.get());
        } else {
            LGNSS_ERROR(this, "Failed to connect device, check connection parameters");
        }
    }

    ~GnssDriverNode() override {
        LGNSS_INFO(this, "===== LingAo GNSS Driver Stopped =====");
        m_ntrip->Stop();
        m_device->Disconnect();
    }

private:
    std::unique_ptr<lingao::xrtk::XrtkDeviceManager> m_device;
    std::shared_ptr<StdMsgAdapter> m_std_adapter;
    std::shared_ptr<NtripModule> m_ntrip;
    std::shared_ptr<EphemerisCache> m_ephemeris_cache;
    std::vector<std::shared_ptr<RosHandlerBase>> m_handlers;

    /**
     * @brief 从 ROS 参数加载传输配置。
     */
    lingao::xrtk::TransportConfig LoadTransportConfig() {
        lingao::xrtk::TransportConfig config;

        auto type_str = DeclareParameter(this, "device.transport_type", std::string("serial"));
        if (type_str == "serial") {
            config.type = lingao::xrtk::TransportType::Serial;
        } else if (type_str == "tcp") {
            config.type = lingao::xrtk::TransportType::Tcp;
        } else if (type_str == "udp") {
            config.type = lingao::xrtk::TransportType::Udp;
        }

        config.serial.port = DeclareParameter(this, "device.port", std::string("/dev/ttyUSB0"));
        config.serial.baudrate = static_cast<uint32_t>(
            DeclareParameter(this, "device.baudrate", 460800));
        config.tcp.host = DeclareParameter(this, "device.tcp_host", std::string(""));
        config.tcp.port = static_cast<uint16_t>(
            DeclareParameter(this, "device.tcp_port", 0));

        LGNSS_INFO(this, "Transport config: type=%s, port=%s, baud=%d",
                   type_str.c_str(), config.serial.port.c_str(),
                   config.serial.baudrate);

        return config;
    }

    /**
     * @brief 加载单个话题配置（从 ROS 参数）。
     */
    TopicConfig LoadTopicConfig(
        const std::string &name,
        const std::string &default_topic,
        const std::string &default_frame_id,
        double default_freq = 10.0,
        bool default_enabled = true) {

        TopicConfig config;
        std::string prefix = "topics." + name + ".";

        // 读取话题属性与显式启用开关
        config.topic = DeclareParameter(this, prefix + "topic", default_topic);
        config.frame_id = DeclareParameter(this, prefix + "frame_id", default_frame_id);
        config.freq = DeclareParameter(this, prefix + "freq", default_freq);
        config.enabled = DeclareParameter(this, prefix + "enabled", default_enabled);

        // 频率限制 [0.1, 20.0]
        if (config.freq < 0.1) {
            LGNSS_WARN(this, "%s freq=%.2f is below minimum, clamped to 0.1Hz",
                       name.c_str(), config.freq);
            config.freq = 0.1;
        }
        if (config.freq > 20.0) {
            LGNSS_WARN(this, "%s freq=%.2f exceeds maximum, clamped to 20.0Hz",
                       name.c_str(), config.freq);
            config.freq = 20.0;
        }

        return config;
    }

    template <typename HandlerT>
    void AddHandler(const TopicConfig &config) {
        if (!config.enabled) {
            return;
        }

        auto handler = std::make_shared<HandlerT>();
        handler->SetTopicConfig(config);
        handler->SetDeviceManager(m_device.get());
        handler->Initialize(this, nullptr, nullptr);
        m_handlers.push_back(handler);
    }

    template <typename HandlerT>
    void AddEphemerisHandler(
        const TopicConfig &config,
        typename HandlerT::MessageCallback callback) {
        auto handler = std::make_shared<HandlerT>();
        handler->SetTopicConfig(config);
        handler->SetMessageCallback(std::move(callback));
        handler->SetDeviceManager(m_device.get());
        handler->Initialize(this, nullptr, nullptr);
        m_handlers.push_back(handler);
    }

    void QueryCurrentEphemerides() {
        const uint16_t message_ids[] = {
            lingao::xrtk::GpsEphHandler::kMessageId,
            lingao::xrtk::GloEphHandler::kMessageId,
            lingao::xrtk::BdsEphHandler::kMessageId,
            lingao::xrtk::Bd3EphHandler::kMessageId,
            lingao::xrtk::GalEphHandler::kMessageId,
        };
        for (const auto message_id : message_ids) {
            if (!m_device->QueryOnce(message_id)) {
                LGNSS_WARN(this, "Failed to query ephemeris message ID: %u",
                           static_cast<unsigned>(message_id));
            }
        }
    }

    /**
     * @brief 初始化所有 Handler。
     */
    void InitializeHandlers() {
        // --- BESTNAV ---
        auto bestnav_config = LoadTopicConfig("BESTNAV", "bestnav", "gnss");
        auto bestpos_config = LoadTopicConfig("BESTPOS", "bestpos", "gnss");

        auto bestnav_handler = std::make_shared<BestNavRosHandler>();
        bestnav_handler->SetTopicConfig(bestnav_config);
        bestnav_handler->SetBestPosTopicConfig(bestpos_config);
        bestnav_handler->SetDeviceManager(m_device.get());
        bestnav_handler->Initialize(this, m_std_adapter, m_ntrip);
        if (bestnav_config.enabled || bestpos_config.enabled) {
            m_handlers.push_back(bestnav_handler);
        }

        // --- BESTNAVH ---
        auto bestnavh_config = LoadTopicConfig("BESTNAVH", "bestnavh", "gnss");
        auto bestposh_config = LoadTopicConfig("BESTPOSH", "bestposh", "gnss");

        auto bestnavh_handler = std::make_shared<BestNavHRosHandler>();
        bestnavh_handler->SetTopicConfig(bestnavh_config);
        bestnavh_handler->SetBestPosTopicConfig(bestposh_config);
        bestnavh_handler->SetDeviceManager(m_device.get());
        bestnavh_handler->Initialize(this, nullptr, nullptr);
        if (bestnavh_config.enabled || bestposh_config.enabled) {
            m_handlers.push_back(bestnavh_handler);
        }

        // --- HEADING ---
        auto heading_config = LoadTopicConfig("HEADING", "heading", "gnss");

        AddHandler<HeadingRosHandler>(heading_config);

        // --- 原始观测 ---
        AddHandler<ObsvMRosHandler>(
            LoadTopicConfig("OBSVM", "obsvm", "gnss", 10.0, false));
        AddHandler<BestSatRosHandler>(
            LoadTopicConfig("BESTSAT", "bestsat", "gnss", 10.0, false));

        // --- 星历 ---
        auto ephemeris_config = LoadTopicConfig(
            "EPHEMERIS_SNAPSHOT", "ephemeris_snapshot", "gnss", 1.0, false);
        if (ephemeris_config.enabled) {
            m_ephemeris_cache = std::make_shared<EphemerisCache>();
            m_ephemeris_cache->Initialize(
                this, ephemeris_config.topic, ephemeris_config.frame_id);

            AddEphemerisHandler<GpsEphRosHandler>(
                LoadTopicConfig("GPSEPH", "gpseph",
                    ephemeris_config.frame_id, 1.0, false),
                [cache = m_ephemeris_cache](const rosmsg::GpsEph &message) {
                    cache->Update(message);
                });
            AddEphemerisHandler<GloEphRosHandler>(
                LoadTopicConfig("GLOEPH", "gloeph",
                    ephemeris_config.frame_id, 1.0, false),
                [cache = m_ephemeris_cache](const rosmsg::GloEph &message) {
                    cache->Update(message);
                });
            AddEphemerisHandler<BdsEphRosHandler>(
                LoadTopicConfig("BDSEPH", "bdseph",
                    ephemeris_config.frame_id, 1.0, false),
                [cache = m_ephemeris_cache](const rosmsg::BdsEph &message) {
                    cache->Update(message);
                });
            AddEphemerisHandler<Bd3EphRosHandler>(
                LoadTopicConfig("BD3EPH", "bd3eph",
                    ephemeris_config.frame_id, 1.0, false),
                [cache = m_ephemeris_cache](const rosmsg::Bd3Eph &message) {
                    cache->Update(message);
                });
            AddEphemerisHandler<GalEphRosHandler>(
                LoadTopicConfig("GALEPH", "galeph",
                    ephemeris_config.frame_id, 1.0, false),
                [cache = m_ephemeris_cache](const rosmsg::GalEph &message) {
                    cache->Update(message);
                });
        }

        // --- 电离层 ---
        AddHandler<GpsIonRosHandler>(
            LoadTopicConfig("GPSION", "gpsion", "gnss", 1.0, false));
        AddHandler<BdsIonRosHandler>(
            LoadTopicConfig("BDSION", "bdsion", "gnss", 1.0, false));
        AddHandler<Bd3IonRosHandler>(
            LoadTopicConfig("BD3ION", "bd3ion", "gnss", 1.0, false));
        AddHandler<GalIonRosHandler>(
            LoadTopicConfig("GALION", "galion", "gnss", 1.0, false));

        // --- UTC ---
        AddHandler<GpsUtcRosHandler>(
            LoadTopicConfig("GPSUTC", "gpsutc", "gnss", 1.0, false));
        AddHandler<BdsUtcRosHandler>(
            LoadTopicConfig("BDSUTC", "bdsutc", "gnss", 1.0, false));
        AddHandler<Bd3UtcRosHandler>(
            LoadTopicConfig("BD3UTC", "bd3utc", "gnss", 1.0, false));
        AddHandler<GalUtcRosHandler>(
            LoadTopicConfig("GALUTC", "galutc", "gnss", 1.0, false));
    }
};

}  // namespace lingao::gnss

/**
 * @brief main 入口。
 */
int main(int argc, char *argv[]) {
    // Ensure UTF-8 locale so ROS1/log4cxx does not replace non-ASCII logs with '?'.
    if (std::setlocale(LC_ALL, "") == nullptr) {
        std::setlocale(LC_ALL, "C.UTF-8");
    }

    lingao::gnss::RosInit(argc, argv);
    lingao::gnss::RosNodePtr node;

#if defined(LINGAO_GNSS_USE_ROS2)
    node = std::make_shared<lingao::gnss::GnssDriverNode>(rclcpp::NodeOptions());
#else
    node = std::make_shared<lingao::gnss::GnssDriverNode>();
#endif

    lingao::gnss::RosSpin(node);
    lingao::gnss::RosShutdown();
    return 0;
}
