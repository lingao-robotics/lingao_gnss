# LingAo GNSS Driver

灵遨科技 GNSS RTK 接收机 ROS1/ROS2 驱动。

## 功能

- 发布 BESTNAV / BESTPOS / HEADING 自定义消息
- 发布 GPSFix / NavSatFix 标准 ROS 消息
- NTRIP CORS 差分数据接收与注入
- 按需发布（无订阅者不消耗资源）
- 远程管理接口预留

## 支持环境

| 平台 | 状态 |
|------|------|
| ROS1 Noetic (Ubuntu 20.04) | 支持 |
| ROS2 Humble+ | 支持 |

## 依赖

| 依赖 | 说明 |
|------|------|
| `lingao_xrtk_sdk` | GNSS 设备通信 SDK |
| `lingao_ntrip_sdk` | NTRIP CORS 客户端 SDK |
| `lingao_gnss_msgs` | 自定义 ROS 消息 |
| `sensor_msgs` | NavSatFix 标准消息 |
| `gps_common` (ROS1) | GPSFix 标准消息 |
| `gps_msgs` (ROS2) | GPSFix 标准消息 |


## 快速开始

### 拉取镜像

`` 方式一：拉取Git(使用GitHub) ``
```bash
mkdir -p ~/lingao_ws/src/
cd ~/lingao_ws/src/
git clone https://github.com/lingao-robotics/lingao_gnss.git
``` 

`` 方式二：使用Gitee拉取Git(国内加速) ``
```bash
mkdir -p ~/lingao_ws/src/
cd ~/lingao_ws/src/
git clone --recursive https://gitee.com/lingao-Robotics/lingao_gnss.git
``` 

### ROS1 编译（catkin build）

`` 安装依赖包 ``
```bash
sudo apt-get update
sudo apt-get install -y \
  ros-$ROS_DISTRO-sensor-msgs \
  ros-$ROS_DISTRO-gps-common
```

`` ROS1 编译 ``

```bash
cd ~/lingao_ws/
catkin build lingao_gnss_msgs lingao_gnss_driver \
  --cmake-args -DLINGAO_GNSS_USE_ROS1=ON -DLINGAO_GNSS_USE_ROS2=OFF
source devel/setup.bash
```

### ROS1 运行

```bash
roslaunch lingao_gnss_driver gnss_driver_ros1.launch

# 使用自定义配置
roslaunch lingao_gnss_driver gnss_driver_ros1.launch \
    driver_params:=/path/to/driver_params.yaml \
    topics_params:=/path/to/msg_topics.yaml
```

### ROS2 编译

`` 安装依赖包 ``
```bash
sudo apt-get update
sudo apt-get install -y \
  ros-$ROS_DISTRO-sensor-msgs \
  ros-$ROS_DISTRO-gps-msgs
```

`` ROS2 编译 ``

```bash
cd ~/lingao_ws/
colcon build --packages-select lingao_gnss_msgs lingao_gnss_driver \
  --cmake-args -DLINGAO_GNSS_USE_ROS2=ON -DLINGAO_GNSS_USE_ROS1=OFF
source install/setup.bash
```

### ROS2 运行

```bash
ros2 launch lingao_gnss_driver gnss_driver.launch.py

# 使用自定义配置
ros2 launch lingao_gnss_driver gnss_driver.launch.py \
    driver_params:=/path/to/driver_params.yaml \
    topics_params:=/path/to/msg_topics.yaml
```

### udev 规则配置

首次使用串口设备前，建议安装 udev 规则（`config/50-lingao_rtk.rules`）：

```bash
cd ~/lingao_ws/src/lingao_ros/lingao_base/lingao_gnss_driver/
sudo cp 50-lingao_rtk.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

## 配置

### ROS2 参数文件

- 驱动参数：`config/ros2/driver_params.yaml`
- 话题参数：`config/ros2/msg_topics.yaml`

```yaml
/**:
  ros__parameters:
    device:
      transport_type: serial
      port: /dev/ttyUSB0
      baudrate: 460800
      tcp_host: ""
      tcp_port: 0

    ntrip:
      enabled: false
      host: "120.253.239.161"
      port: 8002
      user: "username"
      password: "password"
      mountpoint: "RTCM32"
      gga_interval: 1
```

### ROS1 参数文件

- 驱动参数：`config/ros1/driver_params.yaml`
- 话题参数：`config/ros1/msg_topics.yaml`

```yaml
device:
  transport_type: serial
  port: /dev/ttyUSB0
  baudrate: 115200
  tcp_host: ""
  tcp_port: 0
```

### 参数键语义（ROS1/ROS2 对齐）

```yaml
device.transport_type
device.port
device.baudrate
ntrip.enabled
ntrip.host
ntrip.mountpoint
topics.BESTNAV.topic
topics.BESTNAV.freq
```

- `freq`：请求频率 Hz，范围 [0.1, 20.0]
- 不需要的话题可删除或注释禁用
- BESTPOS/BESTPOSH 跟随 BESTNAV/BESTNAVH 的频率

## 话题列表

| 话题 | 消息类型 | 说明 |
|------|---------|------|
| `/bestnav` | `lingao_gnss_msgs/BESTNAV` | 位置+速度（BESTNAV） |
| `/bestnavh` | `lingao_gnss_msgs/BESTNAV` | 高精度位置+速度（BESTNAVH） |
| `/bestpos` | `lingao_gnss_msgs/BESTPOS` | 位置（由 BESTNAV 自动填充） |
| `/bestposh` | `lingao_gnss_msgs/BESTPOS` | 位置（由 BESTNAVH 自动填充） |
| `/heading` | `lingao_gnss_msgs/HEADING` | 航向（UNIHEADING） |
| `/gps` (ROS1) | `gps_common/GPSFix` | 标准 GPS 定位 |
| `/gps` (ROS2) | `gps_msgs/GPSFix` | 标准 GPS 定位 |
| `/fix` | `sensor_msgs/NavSatFix` | 标准卫星定位 |

## 验证矩阵

1. ROS1 编译：`catkin build lingao_gnss_msgs lingao_gnss_driver`
2. ROS1 启动：`roslaunch lingao_gnss_driver gnss_driver_ros1.launch`
3. ROS2 编译：`colcon build --packages-select lingao_gnss_msgs lingao_gnss_driver`
4. ROS2 启动：`ros2 launch lingao_gnss_driver gnss_driver.launch.py`
5. 参数回退：不传配置文件时默认值生效，`freq` 自动 clamp 到 `[0.1, 20.0]`
6. NTRIP 场景：`ntrip.enabled=false` 不启动，配置完整时启动并转发 RTCM

## NTRIP使用说明

详见 [doc/ntrip_usage.md](doc/ntrip_usage.md)
