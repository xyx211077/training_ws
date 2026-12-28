"""B2.1 第四步，从场地入口启动仿真、地图和 AMCL 定位。"""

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

    # 第一步先生成场地、地图文件和 /scan。关掉旧的雷达视图，下面统一打开定位视图。
    # GroupAction 把子启动文件里的 rviz:=false 限制在本组内。
    simulation = GroupAction(actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'scan.launch.py'])),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'rviz': 'false',
                'run_directory': run_directory,
            }.items(),
        ),
    ])

    # 复用第三步的地图服务和它的生命周期管理器。地图来自本次仿真的输出目录。
    map_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'map.launch.py'])),
        launch_arguments={
            'map': PathJoinSubstitution([run_directory, 'localization.yaml']),
        }.items(),
    )

    # AMCL 的算法由 Nav2 提供。这里将话题、坐标系和入口初值交给它。
    amcl = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=[PathJoinSubstitution([share, 'config', 'amcl.yaml'])],
        output='screen',
    )
    # 地图已有自己的管理器，这个管理器只配置和激活 amcl。
    manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_amcl',
        parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': ['amcl']}],
        output='screen',
    )
    viewer = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', PathJoinSubstitution([share, 'rviz', 'localization.rviz'])],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=PathJoinSubstitution([
            EnvironmentVariable('HOME'), '.ros', 'training_b2',
        ])),
        simulation,
        map_server,
        amcl,
        manager,
        viewer,
    ])


# 模块作用总结
# 1. 调用 scan.launch.py 和 map.launch.py，准备 /scan、里程计 TF 和 /map。
# 2. 启动并激活 AMCL，连接 map → odom → base_footprint。
# 3. 默认只打开 RViz2 窗口。此文件不生成路径，也不发速度指令。
