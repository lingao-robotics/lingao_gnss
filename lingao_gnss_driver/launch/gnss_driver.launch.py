"""
LingAo GNSS 驱动 ROS2 启动文件。

使用：ros2 launch lingao_gnss_driver gnss_driver.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """生成启动描述。"""

    pkg_dir = get_package_share_directory('lingao_gnss_driver')

    # 启动参数
    driver_params_file = DeclareLaunchArgument(
        'driver_params',
        default_value=os.path.join(pkg_dir, 'config', 'ros2', 'driver_params.yaml'),
        description='驱动参数配置文件路径'
    )

    topics_params_file = DeclareLaunchArgument(
        'topics_params',
        default_value=os.path.join(pkg_dir, 'config', 'ros2', 'msg_topics.yaml'),
        description='消息话题配置文件路径'
    )

    # 驱动节点
    gnss_driver_node = Node(
        package='lingao_gnss_driver',
        executable='gnss_driver_node',
        name='gnss_driver_node',
        namespace='lingao_gnss',
        output='screen',
        parameters=[
            LaunchConfiguration('driver_params'),
            LaunchConfiguration('topics_params'),
        ],
    )

    return LaunchDescription([
        driver_params_file,
        topics_params_file,
        gnss_driver_node,
    ])
