"""B2.1 第五步，单独查看 Nav2 的全局和局部代价地图。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('training_navigation')
    run_directory = LaunchConfiguration('run_directory')
    # 第四步仍使用 /map 做定位，本组关掉旧视图，避免出现两个 RViz 窗口。
    localization = GroupAction(actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                share, 'launch', 'localization.launch.py'
            ])),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'rviz': 'false',
                'run_directory': run_directory,
            }.items(),
        ),
    ])

    # 同一次场地生成的另一张图包含挡杆。使用独立话题，避免干扰 AMCL。
    planning_map = Node(
        package='nav2_map_server',
        executable='map_server',
        name='planning_map_server',
        parameters=[{
            'use_sim_time': True,
            'yaml_filename': PathJoinSubstitution([run_directory, 'field.yaml']),
            'topic_name': '/planning_map',
            'frame_id': 'map',
        }],
        output='screen',
    )

    def make_costmap(name):
        # 相同程序启动两次。命名空间将两个 costmap 话题分开。
        return Node(
            package='training_navigation',
            executable='costmap_node',
            namespace=name,
            name=name,
            parameters=[PathJoinSubstitution([share, 'config', 'costmaps.yaml'])],
            output='screen',
        )

    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_costmaps',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            # Jazzy 独立代价地图节点不提供常规 Nav2 心跳，由管理器执行状态切换。
            'bond_timeout': 0.0,
            'node_names': [
                'planning_map_server',
                '/global_costmap/global_costmap',
                '/local_costmap/local_costmap',
            ],
        }],
        output='screen',
    )
    viewer = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', PathJoinSubstitution([share, 'rviz', 'costmap.rviz'])],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=PathJoinSubstitution([
            EnvironmentVariable('HOME'), '.ros', 'training_b2',
        ])),
        localization,
        planning_map,
        make_costmap('global_costmap'),
        make_costmap('local_costmap'),
        manager,
        viewer,
    ])


# 模块作用总结
# 1. 复用入口仿真和 AMCL，保留 /map，另用 /planning_map 表示含挡杆的场地。
# 2. 独立启动两张代价地图，便于逐层验证。后续接入规划器和控制器时由它们管理对应地图。
# 3. RViz 查看结果。这个启动文件不发速度指令，也不会自动绕障。
