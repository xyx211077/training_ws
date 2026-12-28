"""B2.1 从入口启动传感器仿真，生成定位用的 /scan。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # A 部分已经接好了底盘、里程计和 TF，这里只需把传感器开关打开。
    control_file = PathJoinSubstitution([
        FindPackageShare('training_control'), 'launch', 'control.launch.py'
    ])
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(control_file),
        launch_arguments={
            'spawn': 'start',
            'sensors': 'true',
            'gui': LaunchConfiguration('gui'),
            'run_directory': LaunchConfiguration('run_directory'),
        }.items(),
    )

    # 将转换节点默认输入 cloud_in 接到 Gazebo 桥接出来的点云话题。
    scan_config = PathJoinSubstitution([
        FindPackageShare('training_navigation'), 'config', 'scan.yaml'
    ])
    converter = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='lidar_to_scan',
        parameters=[scan_config],
        remappings=[('cloud_in', '/training/lidar/points'), ('scan', '/scan')],
        output='screen',
    )

    # -d 指定打开时使用的视图。RViz 与传感器共用 Gazebo 的 /clock。
    view_config = PathJoinSubstitution([
        FindPackageShare('training_navigation'), 'rviz', 'scan.rviz'
    ])
    viewer = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', view_config],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        # gui 控制 Gazebo 窗口，rviz 控制 ROS 数据可视化窗口。
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=''),
        simulation,
        converter,
        viewer,
    ])


# 模块作用总结
# 1. 复用 control.launch.py，从默认入口启动带传感器的机器人。
# 2. 用 scan.yaml 配置点云转换节点。订阅 /scan 后开始处理点云。
# 3. 传入 rviz:=true 时，在 odom 下显示机器人、坐标轴和扫描点。
# 4. 本文件没有发送速度指令，也没有启动机械臂抓取或地图定位。
