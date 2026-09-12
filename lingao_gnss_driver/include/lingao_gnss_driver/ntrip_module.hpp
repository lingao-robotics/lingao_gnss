/**
 * @file ntrip_module.hpp
 * @brief NTRIP 服务集成模块。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "lingao_gnss_driver/ros_api.hpp"
#include "lingao_gnss_driver/ros_msgs.hpp"
#include "lingao_xrtk_sdk/xrtk_device_manager.hpp"

namespace lingao::ntrip {
struct NtripConfig;
class NtripReceiverManager;
enum class NtripState;
enum class NtripError;
}  // namespace lingao::ntrip

namespace lingao::gnss {

/**
 * @brief NTRIP CORS 差分数据接收模块。
 *
 * 从 ROS 参数/YAML 读取配置，接收 RTCM 数据后通过
 * XrtkDeviceManager::WriteRawData() 转发到接收机。
 */
class NtripModule {
public:
    NtripModule();
    ~NtripModule();

    /**
     * @brief 初始化并启动 NTRIP 服务。
     * @param node ROS 节点指针（用于读取参数和日志）
     * @param device XRTK 设备管理器（用于写入 RTCM 数据）
     */
    void Initialize(RosNodeBase *node, lingao::xrtk::XrtkDeviceManager *device);

    /// 停止 NTRIP 服务
    void Stop();

    /// 更新位置（由 Handler 调用，触发 GGA 上报）
    void UpdatePosition(double lat, double lon);

#if defined(LINGAO_GNSS_ENABLE_NTRIP)
    /// 运行时更新配置（由远程管理模块调用）
    void UpdateConfig(const lingao::ntrip::NtripConfig &config);
#endif

    /// 是否已启用
    bool IsEnabled() const { return m_enabled; }

private:
    enum class Status : std::uint8_t {
        Disabled = 0,
        NotStarted = 1,
        StatusTimeout = 2,
        Connecting = 3,
        Connected = 4,
        Active = 5,
        Disconnected = 6,
        AuthError = 7,
        MountpointError = 8,
        StreamTimeout = 9,
        OutputError = 10,
        ConfigError = 11,
    };

    void SetStatus(Status status);
    void PublishStatus();
#if defined(LINGAO_GNSS_ENABLE_NTRIP)
    static Status StatusFromState(lingao::ntrip::NtripState state);
    static Status StatusFromError(lingao::ntrip::NtripError error);
#endif

    RosNodeBase *m_node = nullptr;
    lingao::xrtk::XrtkDeviceManager *m_device = nullptr;
    RosPublisher<rosmsg::UInt8> m_statusPublisher;
    std::atomic<std::uint8_t> m_status{
        static_cast<std::uint8_t>(Status::Disabled)};
    RosTimer m_statusTimer;
#if defined(LINGAO_GNSS_ENABLE_NTRIP)
    std::unique_ptr<lingao::ntrip::NtripReceiverManager> m_ntrip;
#endif
    bool m_enabled = false;
};

}  // namespace lingao::gnss
