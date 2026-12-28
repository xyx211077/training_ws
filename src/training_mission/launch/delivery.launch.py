"""从默认入口启动一次完整的四物资搬运，结束后保留场地供验收。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    control = PathJoinSubstitution([
        FindPackageShare('training_control'), 'launch', 'control.launch.py',
    ])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=''),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(control),
            launch_arguments={
                'gui': LaunchConfiguration('gui'),
                'run_directory': LaunchConfiguration('run_directory'),
                'base_limits': PathJoinSubstitution([
                    FindPackageShare('training_mission'), 'config', 'delivery_limits.yaml',
                ]),
                'sensors': 'true',
                'spawn': 'start',
            }.items(),
        ),
        Node(package='training_mission', executable='delivery', output='screen'),
    ])


# 模块作用总结
# 启动默认场地、激光雷达、底盘和机械臂控制器。任务程序等待接口就绪后自动开始计时。
# 搬运程序独占速度话题，运行时请勿同时启动遥控或另一个导航程序。
