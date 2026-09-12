"""启动用于原始 GNSS 数据采集的 ROS2 驱动配置。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """生成原始数据采集启动描述。"""
    package_dir = get_package_share_directory('lingao_gnss_driver')
    config_dir = os.path.join(package_dir, 'config', 'ros2')

    return LaunchDescription([
        Node(
            package='lingao_gnss_driver',
            executable='gnss_driver_node',
            name='gnss_driver_node',
            namespace='lingao_gnss',
            output='screen',
            parameters=[
                os.path.join(config_dir, 'driver_params_raw_data.yaml'),
                os.path.join(config_dir, 'msg_topics_raw_data.yaml'),
            ],
        ),
    ])
