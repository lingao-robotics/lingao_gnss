# LingAo GNSS Driver NTRIP 使用说明

## 1. 功能说明

`lingao_gnss_driver` 通过 `NtripModule` 集成 NTRIP CORS 差分服务，工作流程如下：

1. 从参数读取 NTRIP 配置（`ntrip.*`）。
2. 建立到 CORS 的连接并接收 RTCM 数据。
3. 将 RTCM 数据写入 GNSS 设备（`XrtkDeviceManager::WriteRawData`）。
4. 从 BESTNAV/BESTNAVH 实时更新当前位置，驱动 NTRIP GGA 上报。

## 2. 前置条件

## 2.1 构建层面

- CMake 选项 `LINGAO_GNSS_ENABLE_NTRIP` 需要为 `ON`（默认即为 `ON`）。
- 编译时需能找到 `lingao_ntrip_sdk`（本地安装、同级源码目录或 Git 回退）。

## 2.2 运行层面

- 网络可达 NTRIP CORS 服务（`host:port`）。
- 具备有效账号与挂载点（`user/password/mountpoint`）。
- GNSS 设备能正常输出 BESTNAV/BESTNAVH（用于位置更新和 GGA）。

## 3. 参数说明（driver_params.yaml）

NTRIP 相关参数如下：

| 参数 | 类型 | 默认值（代码） | 说明 |
|------|------|---------------|------|
| `ntrip.enabled` | bool | `false` | 是否启用 NTRIP 模块 |
| `ntrip.host` | string | `""` | CORS 主机地址 |
| `ntrip.port` | int | `8002` | CORS 端口 |
| `ntrip.user` | string | `""` | 账号 |
| `ntrip.password` | string | `""` | 密码 |
| `ntrip.mountpoint` | string | `""` | 挂载点 |
| `ntrip.gga_interval` | int | `1` | GGA 上报间隔（秒） |

注意：
- 当 `ntrip.enabled=true` 且 `host/mountpoint` 任一为空时，模块会打印告警并跳过启动。
- 示例配置文件里通常给了业务默认值，但代码默认值仍以本表为准。

## 4. 配置示例

## 4.1 ROS2 配置（`config/ros2/driver_params.yaml`）

```yaml
/**:
  ros__parameters:
    ntrip:
      enabled: true
      host: "your.cors.host"
      port: 8002
      user: "your_user"
      password: "your_password"
      mountpoint: "RTCM32"
      gga_interval: 1
```

## 4.2 ROS1 配置（`config/ros1/driver_params.yaml`）

```yaml
ntrip:
  enabled: true
  host: "your.cors.host"
  port: 8002
  user: "your_user"
  password: "your_password"
  mountpoint: "RTCM32"
  gga_interval: 1
```

## 5. 启动方法

## 5.1 ROS2

```bash
ros2 launch lingao_gnss_driver gnss_driver.launch.py \
  driver_params:=/path/to/driver_params.yaml \
  topics_params:=/path/to/msg_topics.yaml
```

## 5.2 ROS1

```bash
roslaunch lingao_gnss_driver gnss_driver_ros1.launch \
  driver_params:=/path/to/driver_params.yaml \
  topics_params:=/path/to/msg_topics.yaml
```

## 6. 运行验证

启动后可重点观察日志：

- `NTRIP service is disabled`：未启用（`ntrip.enabled=false`）。
- `NTRIP config incomplete (empty host/mountpoint), skip start`：配置不完整。
- `[NTRIP] ...`：来自 `lingao_ntrip_sdk` 的连接/状态日志。
- `Failed to start NTRIP service`：连接建立失败。

同时建议检查 GNSS 话题是否正常输出（BESTNAV/BESTNAVH），确保位置在持续更新：

```bash
ros2 topic echo /lingao_gnss/bestnav --once
# 或 ROS1:
# rostopic echo /lingao_gnss/bestnav -n 1
```

## 7. 常见问题排查

## 7.1 编译时报找不到 NTRIP SDK

可通过以下方式之一解决：

- 设置 `-DLINGAO_NTRIP_SDK_ROOT=/path/to/lingao_ntrip_sdk`。
- 设置环境变量 `LINGAO_NTRIP_SDK_ROOT`。
- 将 SDK 源码放到同级目录 `../lingao_ntrip_sdk`。

## 7.2 参数已开启但未生效

按顺序检查：

1. `ntrip.enabled` 是否确实为 `true`。
2. `host` 和 `mountpoint` 是否非空。
3. 账号密码是否正确、CORS 白名单是否放行。
4. 设备是否正常输出 BESTNAV/BESTNAVH（影响 GGA 位置上报）。

## 7.3 网络连接不稳定

建议：

- 先在同网络环境下用 `ping`/`nc` 验证 CORS 连通性。
- 增大 `ntrip.gga_interval`，降低上报压力（例如 2~5 秒）。
- 检查移动网络 NAT、企业防火墙和端口策略。
