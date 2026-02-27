/**
 * @file remote_module.hpp
 * @brief 远程管理模块预留接口（闭源实现）。
 * @copyright Copyright (C) 2026, LingAo Robotics, INC.
 *
 * 远程管理模块通过 WebSocket 远程穿透，允许客户：
 *   - 查看接收机状态（BestNav 数据、设备状态、NTRIP 状态）
 *   - 远程配置 NTRIP 服务（保存后动态生效）
 *   - 远程配置接收机参数
 *
 * 配置优先级：远程配置 > YAML 配置
 * 不可达时：回退 YAML 配置，不阻塞启动
 */

#pragma once

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>

#include "lingao_gnss_driver/ros_api.hpp"
#if defined(LINGAO_GNSS_ENABLE_NTRIP)
#include "lingao_ntrip_sdk/ntrip_config.hpp"
#endif
#include "lingao_xrtk_sdk/xrtk_device_manager.hpp"

namespace lingao::gnss {

/**
 * @brief 远程管理模块抽象接口。
 */
class RemoteModule {
public:
    virtual ~RemoteModule() = default;

    /// 初始化
    virtual void Initialize(RosNodeBase *node) = 0;

    // --- 数据访问（远程页面展示） ---

    /// BestNav 数据更新通知
    virtual void OnBestNavUpdated(
        double lat, double lon, double hgt,
        uint32_t sol_status, uint32_t pos_type) = 0;

    /// 设备状态变化
    virtual void OnDeviceStateChanged(lingao::xrtk::DeviceState state) = 0;

    // --- 配置管理 ---

#if defined(LINGAO_GNSS_ENABLE_NTRIP)
    /// 获取远程保存的 NTRIP 配置（nullopt = 无远程配置）
    virtual std::optional<lingao::ntrip::NtripConfig> GetSavedNtripConfig() = 0;
#endif

    /// 获取远程保存的自定义参数
    virtual std::optional<std::map<std::string, std::string>> GetSavedCustomParams() = 0;

    /// 配置变更回调（远程保存后动态触发）
    using ConfigChangedCallback = std::function<void()>;
    virtual void SetConfigChangedCallback(ConfigChangedCallback cb) = 0;

    /// 远程是否已连接
    virtual bool IsConnected() const = 0;
};

}  // namespace lingao::gnss
