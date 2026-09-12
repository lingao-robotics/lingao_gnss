^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package lingao_gnss_driver
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.1.0 (2026-09-05)
------------------

* 新增 ROS 1/ROS 2 原始数据采集配置和 ``gnss_raw_data`` 启动文件，默认采集 OBSVM、组合星历、电离层、UTC 与定位对照数据。
* 新增 OBSVM 发布链路，使用传感器数据 QoS 发布原始多星多频观测。
* 新增 GPS、GLONASS、BDS-2、BDS-3 和 Galileo 星历解码与缓存，按各系统卫星标识维护最新数据并发布 ``EphemerisSnapshot`` 组合快照。
* 新增 GPS、BDS-2、BDS-3 和 Galileo 电离层、UTC 消息发布，低频数据采用 ROS 1 latch 或 ROS 2 transient-local QoS。
* 在 ROS 消息中保留完整 N4 二进制头；``std_msgs/Header.stamp`` 表示 ROS 接收时间，接收机时间保存在 ``receiver_header``。
* 为话题配置增加显式 ``enabled`` 开关，仅加载已启用的接收机 Handler；BESTNAV/BESTPOS 与 BESTNAVH/BESTPOSH 可按组合需求启用。
* 启动星历快照时主动查询当前五类星历；ROS 1 低频话题新增订阅者后限频查询一次当前数据。
* 新增 SDK 数据到 ROS 消息的集中转换层及单元测试，覆盖 OBSVM、星历、电离层、UTC 和星历缓存。
* 新增 ``/lingao_ntrip/status`` 状态发布，并仅在定位解有效时更新 NTRIP GGA 位置。

1.0.0 (2026-02-27)
------------------

* 首次发布 ``lingao_gnss_driver``。
* 提供 ROS 1/ROS 2 GNSS 驱动、BESTNAV、BESTPOS、HEADING 发布及可选 NTRIP 差分数据注入。
