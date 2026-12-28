"""B2.1 第三步，加载场地栅格地图。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    # 这里约定仿真使用 ~/.ros/training_b2 作为 run_directory。
    # 默认选择 localization.yaml，它不把低矮挡杆当成固定墙体。
    default_map = PathJoinSubstitution([
        EnvironmentVariable('HOME'), '.ros', 'training_b2', 'localization.yaml'
    ])

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            # map_server 读取这个 YAML，再根据 image 字段找到 PGM 图片。
            'yaml_filename': LaunchConfiguration('map'),
        }],
    )

    # Nav2 的 map_server 是生命周期节点，只有切换到 active 后才会发布地图。
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['map_server'],
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='地图 YAML 文件的绝对路径',
        ),
        map_server,
        lifecycle_manager,
    ])


# 模块作用总结
# 1. 启动 nav2_map_server，读取 localization.yaml 和对应的 localization.pgm。
# 2. 启动生命周期管理器，把 map_server 从 unconfigured 切换到 active。
# 3. active 后发布 /map，地图尺寸等信息在消息的 info 字段里。定位由 AMCL 负责。
