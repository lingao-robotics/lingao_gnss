^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package lingao_gnss_msgs
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.1.0 (2026-09-05)
------------------

* 新增 ``N4BinaryHeader``，保留接收机消息编号、时间基准、周数、周内毫秒、时间状态和协议版本等二进制头信息。
* 新增 ``OBSVM`` 与 ``OBSVMObservation``，提供多星多频原始伪距、载波相位、多普勒、信噪比、锁定时间、有效标志和 GLONASS 频点信息。
* 新增 GPS、GLONASS、BDS-2、BDS-3 和 Galileo 星历消息，并新增 ``EphemerisSnapshot`` 组合快照消息。
* 新增 GPS、BDS-2、BDS-3 和 Galileo 电离层及 UTC 参数消息。
* 统一使用含物理单位的语义化字段名，区分 ROS 接收时间和接收机原始时间信息。
* 在 ROS 1 与 ROS 2 的消息生成配置中注册全部新增接口。

1.0.2500 (2026-02-27)
-----------------------

* 首次发布 ``lingao_gnss_msgs``。
* 提供 BESTNAV、BESTPOS、HEADING、GNSS 头信息及定位状态相关消息。
