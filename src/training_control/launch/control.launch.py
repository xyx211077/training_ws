"""Start the supplied Gazebo field and activate the base and arm controllers."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 入口先组装启动动作，最后由 Launch 系统执行 return 里的列表。
    # 下面三个路径在启动时拼接。FindPackageShare 找的是安装目录，
    # 可用 ros2 pkg prefix --share training_control 查看它在本机的位置。
    robot_xacro = PathJoinSubstitution([
        FindPackageShare('training_control'),
        'urdf',
        'training_robot_control.urdf.xacro',
    ])
    controllers_file = PathJoinSubstitution([
        FindPackageShare('training_control'),
        'config',
        'controllers.yaml',
    ])
    simulation_launch = PathJoinSubstitution([
        FindPackageShare('training_bringup'),
        'launch',
        'sim.launch.py',
    ])

    # 复用考核方的场地。字典左边是子文件的参数名，右边在运行时取当前值。
    # 例如命令行传入 spawn:=pickup，sim.launch.py 就会把车放到物资块前。
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch),
        launch_arguments={
            'gui': LaunchConfiguration('gui'),
            'sensors': LaunchConfiguration('sensors'),
            'spawn': LaunchConfiguration('spawn'),
            'seed': LaunchConfiguration('seed'),
            'bar_gap': LaunchConfiguration('bar_gap'),
            'run_directory': LaunchConfiguration('run_directory'),
            # 追踪模型时，从这里跳到 sim.launch.py 的 xacro.process_file()。
            'robot_xacro': LaunchConfiguration('robot_xacro'),
        }.items(),
    )

    # 这里的 Node 描述一个短暂运行的 spawner 进程。它通过服务请求管理器
    # 加载并激活关节状态广播器，之后由广播器持续发布 /joint_states。
    joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        name='joint_state_broadcaster_spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager',
            # Gazebo 加载机器人后才会创建管理器，最多等它 60 秒。
            '--controller-manager-timeout',
            '60',
        ],
    )

    # 第二个 spawner 使用同一管理器。第一个命令行参数指定控制器实例名，
    # 要能在 controllers.yaml 的 controller_manager 参数中找到对应的 type。
    def register_controllers(context):
        # 导航入口会在局部作用域中包含本文件。先读取限速，再注册退出回调。
        # 等 spawner 退出后才读取时，局部 launch 参数可能已经失效。
        # 四箱任务可单独覆盖速度限制，其他入口沿用原来的控制参数。
        args = ['diff_drive_controller', '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '60', '--param-file', controllers_file]
        limits = LaunchConfiguration('base_limits').perform(context)
        if limits:
            args.extend(['--param-file', limits])
        diff_drive_controller = Node(
            package='controller_manager', executable='spawner',
            name='diff_drive_controller_spawner', output='screen', arguments=args,
        )
        # 退出不保证成功。用 ros2 control list_controllers 核实三者均为 active。
        return [RegisterEventHandler(OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[diff_drive_controller, arm_controller],
        ))]

    arm_controller = Node(
        package='controller_manager',
        executable='spawner',
        name='arm_controller_spawner',
        output='screen',
        arguments=[
            'arm_controller',
            '--controller-manager',
            '/controller_manager',
            '--controller-manager-timeout',
            '60',
            '--param-file',
            controllers_file,
        ],
    )

    # DeclareLaunchArgument 给出默认值。命令行可以覆盖，例如 gui:=false。
    return LaunchDescription([
        DeclareLaunchArgument('base_limits', default_value='',
                              description='Optional velocity limits for the base controller.'),
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Run the Gazebo GUI.',
        ),
        DeclareLaunchArgument(
            'sensors',
            default_value='false',
            choices=['true', 'false'],
            description='Enable the supplied camera and LiDAR.',
        ),
        DeclareLaunchArgument(
            'spawn',
            default_value='start',
            choices=['start', 'pickup'],
            description='Start at the entrance or at the fixed pickup station.',
        ),
        DeclareLaunchArgument(
            'seed',
            default_value='7',
            description='Random seed for the far-row block order.',
        ),
        DeclareLaunchArgument(
            'bar_gap',
            default_value='1.0',
            description='Passage width between the low barriers.',
        ),
        DeclareLaunchArgument(
            'run_directory',
            default_value='',
            description='Optional directory for generated world and map files.',
        ),
        DeclareLaunchArgument(
            'robot_xacro',
            # 这里用本包带控制接口的模型覆盖原场地的默认模型。
            default_value=robot_xacro,
            description='Robot Xacro containing ros2_control interfaces.',
        ),
        # 仿真和第一个 spawner 可以同时启动，后者会等管理器就绪。
        simulation,
        # 先注册事件，再启动第一个 spawner，避免漏掉短进程的退出事件。
        OpaqueFunction(function=register_controllers),
        joint_state_broadcaster,
    ])

# 模块作用总结
# 1. 找到控制用 Xacro、controllers.yaml 和考核方的 sim.launch.py。
# 2. 复用 sim.launch.py 启动场地、Gazebo、机器人描述和仿真时间。
# 3. 通过 spawner 请求 controller_manager 加载 joint_state_broadcaster。
# 4. 等第一个 spawner 结束后，再请求加载 diff_drive_controller 和 arm_controller。
# 5. 最终得到四轮速度控制、机械臂轨迹控制、/joint_states、/diff_drive_controller/odom 和 odom TF。
