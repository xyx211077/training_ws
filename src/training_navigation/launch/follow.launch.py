"""B2.1 第七步，选择目标后让仿真底盘跟踪规划路径。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('training_navigation')

    # 继续使用第六步的仿真、定位、全局规划和 RViz，只在这里开启自动跟踪。
    planning = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'planner.launch.py'])),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'rviz': LaunchConfiguration('rviz'),
            'run_directory': LaunchConfiguration('run_directory'),
            'follow_path': 'true',
            'use_bt': LaunchConfiguration('use_bt'),
        }.items(),
    )

    # controller_server 内部创建 local_costmap，复用第五步的局部地图参数。
    controller = Node(
        package='nav2_controller',
        executable='controller_server',
        parameters=[
            PathJoinSubstitution([share, 'config', 'costmaps.yaml']),
            PathJoinSubstitution([share, 'config', 'controller.yaml']),
        ],
        remappings=[('cmd_vel', '/diff_drive_controller/cmd_vel')],
        output='screen',
    )
    manager = Node(
        # 第八步用一个管理器按顺序激活所有导航服务。
        condition=UnlessCondition(LaunchConfiguration('use_bt')),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_controller',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['controller_server'],
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_bt', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=PathJoinSubstitution([
            EnvironmentVariable('HOME'), '.ros', 'training_b2',
        ])),
        planning,
        controller,
        manager,
    ])


# 模块作用总结
# use_bt 供第八步内部调用，启用后由 navigation.launch.py 统一管理导航节点。
# 复用第六步入口并打开跟踪开关，启动控制器及其生命周期管理器。
# 收到目标并规划成功后，控制器通过重映射向差速底盘发送速度。
