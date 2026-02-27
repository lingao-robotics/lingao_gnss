# lingao_gnss_msgs

`lingao_gnss_msgs` 是灵遨科技 GNSS 接收机的 ROS 接口定义包，提供驱动与上层应用共用的 `.msg` 消息类型。

该包仅包含消息定义，不包含可执行节点。`lingao_gnss_driver` 会发布本包中的自定义消息。

## 包信息

- 包名: `lingao_gnss_msgs`
- 版本: `1.0.2500`
- 描述: `Ling Ao GNSS receiver message definitions`
- 许可证: `Proprietary`
- 适配: ROS1 (`catkin`) / ROS2 (`ament_cmake`)

## 消息接口列表

| 消息 | 说明 |
|------|------|
| `GnssHeader.msg` | 接收机原始 GNSS 报文头字段（message id/type、GPS 周、接收机状态等） |
| `BESTPOS.msg` | 最优位置解（经纬高、标准差、卫星数量、扩展状态等） |
| `BESTNAV.msg` | 最优导航解（位置 + 速度） |
| `HEADING.msg` | 航向解（基线长度、heading/pitch、卫星使用情况、解来源等） |
| `SolutionStatus.msg` | 解状态枚举 + `status` 字段 |
| `PositionOrVelocityType.msg` | 位置/速度类型枚举 + `type` 字段 |
| `SolutionSource.msg` | 解来源位字段 + `source` 字段 |
| `BestExtendedSolutionStatus.msg` | 扩展解状态位定义 + `status` 字段 |

## 常用字段说明

- `std_msgs/Header header`: ROS 时间戳与 frame 信息。
- `GnssHeader gnss_header`: 设备层报文元数据（message_name、message_id、gps_week_number 等）。
- `SolutionStatus sol_status`: 解算结果状态。
- `PositionOrVelocityType pos_type`: 解算类型（RTK、PPP、SINGLE 等）。

## 构建

### ROS2

```bash
source /opt/ros/humble/setup.bash
cd <your_ws>
colcon build --packages-select lingao_gnss_msgs
source install/setup.bash
```

### ROS1

```bash
source /opt/ros/noetic/setup.bash
cd <your_ws>
catkin build lingao_gnss_msgs
source devel/setup.bash
```

## 接口查看

### ROS2

```bash
ros2 interface list | grep lingao_gnss_msgs
ros2 interface show lingao_gnss_msgs/msg/BESTNAV
```

### ROS1

```bash
rosmsg list | grep lingao_gnss_msgs
rosmsg show lingao_gnss_msgs/BESTNAV
```

## 在其他包中依赖

### package.xml

```xml
<depend>lingao_gnss_msgs</depend>
```

### CMakeLists.txt (ROS2)

```cmake
find_package(lingao_gnss_msgs REQUIRED)
ament_target_dependencies(your_node lingao_gnss_msgs)
```

### CMakeLists.txt (ROS1)

```cmake
find_package(catkin REQUIRED COMPONENTS lingao_gnss_msgs)
catkin_package(CATKIN_DEPENDS lingao_gnss_msgs)
```

## 相关包

- `lingao_gnss_driver`: 设备驱动与消息发布节点
- `lingao_xrtk_sdk`: 接收机通信 SDK
- `lingao_ntrip_sdk`: NTRIP 客户端 SDK（按需）
