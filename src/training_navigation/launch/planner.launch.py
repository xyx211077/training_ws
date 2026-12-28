"""B2.1 第六步，在 RViz 中选择目标，使用 Nav2 规划全局路径。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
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

    # planner_server 内部会创建并管理 global_costmap，所以不再启动独立 costmap_node。
    planner = Node(
        package='nav2_planner',
        executable='planner_server',
        parameters=[
            PathJoinSubstitution([share, 'config', 'costmaps.yaml']),
            PathJoinSubstitution([share, 'config', 'planner.yaml']),
        ],
        output='screen',
    )
    # 先激活含挡杆的地图，再激活规划器。
    manager = Node(
        # 第八步用一个管理器按顺序激活所有导航服务。
        condition=UnlessCondition(LaunchConfiguration('use_bt')),
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_planner',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['planning_map_server', 'planner_server'],
        }],
        output='screen',
    )
    # 把 RViz 的目标点话题转换成规划 Action 请求。
    client = Node(
        # bt_navigator 也接收 /goal_pose，两者只能启动一个。
        condition=UnlessCondition(LaunchConfiguration('use_bt')),
        package='training_navigation',
        executable='plan_goal',
        parameters=[{
            'use_sim_time': True,
            'follow_path': LaunchConfiguration('follow_path'),
        }],
        output='screen',
    )
    viewer = Node(
        package='rviz2',
        executable='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', PathJoinSubstitution([share, 'rviz', 'planner.rviz'])],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('follow_path', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_bt', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('run_directory', default_value=PathJoinSubstitution([
            EnvironmentVariable('HOME'), '.ros', 'training_b2',
        ])),
        localization,
        planning_map,
        planner,
        manager,
        client,
        viewer,
    ])


# 模块作用总结
# use_bt 供第八步内部调用，启用后由 navigation.launch.py 统一管理导航节点。
# 1. 复用仿真和 AMCL。定位读取 /map，全局代价地图读取含挡杆的 /planning_map。
# 2. planner_server 管理全局代价地图并加载 NavFn 插件。
# 3. plan_goal 接收目标并请求规划，RViz 显示 /plan。默认只规划，第七步传入 follow_path 开启跟踪。
