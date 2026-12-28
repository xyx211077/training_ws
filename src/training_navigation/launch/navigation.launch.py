"""B2.1 第八步，交给 Nav2 行为树周期重规划和失败重试。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('training_navigation')
    config = PathJoinSubstitution([share, 'config', 'navigation.yaml'])

    # 复用第七步，关闭 plan_goal 和两个独立管理器，避免重复收目标和重复激活。
    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'follow.launch.py'])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'run_directory': LaunchConfiguration('run_directory'),
            'use_bt': 'true',
        }.items(),
    )
    behaviors = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        parameters=[config],
        output='screen',
    )
    navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        parameters=[config, {
            'default_nav_to_pose_bt_xml': PathJoinSubstitution([share, 'config', 'navigate.xml']),
        }],
        output='screen',
    )
    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            # 先准备规划、跟踪和等待服务，最后才允许接收导航目标。
            'node_names': [
                'planning_map_server', 'planner_server', 'controller_server',
                'behavior_server', 'bt_navigator',
            ],
        }],
        output='screen',
    )
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=PathJoinSubstitution([
            EnvironmentVariable('HOME'), '.ros', 'training_b2',
        ])),
        base,
        behaviors,
        navigator,
        manager,
    ])


# 模块作用总结
# 第六、七步保留原有入口。第八步用 bt_navigator 读取 navigate.xml，
# 统一调度规划、跟踪与等待。定位仍由第四步的管理器激活。
