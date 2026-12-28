# B2.1 第八步 · 从一次跟踪到自动重规划

工作区已完成本步。想看车先读第 1 节，想复刻就从第七步的副本按第 2～7 节操作。
第 8 节是可选的临时封路实验。所有文件路径相对于 `~/workspace/training_ws/src/training_navigation`。

## 1. 先发一次目标

先在上次仿真的终端按 Ctrl+C。只需启动第八步，它会调用前面的启动文件。
终端一从任意目录执行下面两行。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation navigation.launch.py
```

终端二先确认导航器已激活。如果暂时是 inactive，等定位和地图就绪再查一次。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /bt_navigator
```

看到 `active [3]` 后，复制这一整行。目标是场地配置中右上方的归位区中心，终点朝向地图 +X。

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 4.85, y: 1.35}, orientation: {w: 1.0}}}}"
```

也可用 RViz 的 **2D Goal Pose** 选一个空地并拖动方向。两种方式选一种即可。
发一次目标，终端一反复出现 `Passing new path to controller.` 代表规划器持续更新路线。
用终端二发送 Action 时，等待最终的 `SUCCEEDED` 或 `ABORTED`。只看到 `Goal accepted` 表示刚接单。

## 2. 新建 config/navigate.xml，整段复制

先看第七步 [plan_goal.cpp](src/plan_goal.cpp) 中的 `request_follow(result.path)`。
当时用一个函数把规划结果交给跟踪客户端。现在两个节点通过行为树的共享数据区（黑板）读写同一条路径。

```xml
<root BTCPP_format="4" main_tree_to_execute="Navigate">
  <BehaviorTree ID="Navigate">
    <!-- 第一个子节点负责导航。失败后执行第二个子节点，最多再试 3 次。 -->
    <RecoveryNode number_of_retries="3">
      <PipelineSequence>
        <!-- 首次先求出一条路径。行驶中约每秒重新规划一次。 -->
        <RateController hz="1.0">
          <Fallback>
            <!-- 接近终点且原路仍然有效时，保留最后一段，让控制器完成朝向调整。 -->
            <Sequence>
              <Inverter>
                <GlobalUpdatedGoal/>
              </Inverter>
              <GoalReached goal="{goal}" global_frame="map" robot_base_frame="base_footprint"/>
              <IsPathValid path="{path}"/>
            </Sequence>
            <ComputePathToPose goal="{goal}" path="{path}" planner_id="GridBased"
                               error_code_id="{compute_path_error_code}"/>
          </Fallback>
        </RateController>
        <!-- 读同一个 {path}，路径变化时把新路线交给正在运行的控制器。 -->
        <FollowPath path="{path}" controller_id="FollowPath"
                    goal_checker_id="goal_checker" progress_checker_id="progress_checker"
                    error_code_id="{follow_path_error_code}"/>
      </PipelineSequence>
      <!-- 停车后重置代价地图，让雷达重新观测。等待期间不主动倒车或旋转。 -->
      <Sequence>
        <ClearEntireCostmap service_name="global_costmap/clear_entirely_global_costmap"/>
        <ClearEntireCostmap service_name="local_costmap/clear_entirely_local_costmap"/>
        <Wait wait_duration="2.0"/>
      </Sequence>
    </RecoveryNode>
  </BehaviorTree>
</root>

<!-- 模块作用总结
  从黑板读取目标，反复规划和跟踪。导航失败时重建地图，等待后再重试，次数耗尽则报告失败。
  本树只处理一次到点导航。搬运顺序和机械臂动作由后续任务树管理。
-->
```

按下面的次序看这棵树。

1. `goal="{goal}"` 左边是节点的输入口，右边的大括号表示从黑板取出目标。规划器把结果写入 `{path}`。
2. `FollowPath` 读取同一个 `{path}`。它用的三个插件名都来自第七步的 controller.yaml。
3. `PipelineSequence` 先等第一条路径，再开始跟踪。跟踪尚未结束时，它仍允许前面的规划节点继续运行。
4. `RateController` 将重新发起规划的频率限制在约 1 Hz。每次先看 Fallback 的第一个分支，只有目标未改变、接近目标且原路径仍可用时才沿用原路。否则执行 ComputePathToPose。
   本机 GoalReached 的距离阈值是 0.25 m，这里只用它决定是否重算。最终是否到达仍由 FollowPath 和第七步的 goal_checker 判断，避免最后调方向时反复改路径。车速仍由 controller.yaml 中的 20 Hz 循环更新。
5. 如果规划或跟踪失败，`RecoveryNode` 转去执行第二个子节点 `Sequence`。依次请求重置全局图、局部图，再等 2 秒让传感器重新观察。重置服务不改场地文件，不移除实物。
6. 恢复分支成功后再试导航，最多重试 3 次。一直没有路径时会报告失败。恢复分支本身失败也会提前结束。

1 Hz、2 秒和 3 次是为练习选择的参数。重置可能暂时丢失被遮挡的点云障碍，等待只能给地图更新留时间，无法保证看到所有障碍。
本步在仿真中空载运行，不包含载货轮廓、主动倒车和原地旋转脱困。

## 3. 新建 config/navigation.yaml，整段复制

`bt_navigator` 负责运行行为树，`behavior_server` 负责执行 Wait。
`base_footprint` 和里程计来自 training_control/config/controllers.yaml。
控制器每 50 ms 更新一次，本机取消等待默认 20 ms，有时早于控制器的回复。这里将回执等待设为 250 ms，和停车等待 2 秒分开理解。

```yaml
bt_navigator:
  ros__parameters:
    use_sim_time: true
    global_frame: map
    robot_base_frame: base_footprint
    odom_topic: /diff_drive_controller/odom
    # 单位毫秒。控制周期约 50 ms，给取消跟踪后的结果回传留出时间。
    default_cancel_timeout: 250
    # 地图重置服务也需要等待回执。
    default_server_timeout: 250
    navigators: ["navigate_to_pose"]
    navigate_to_pose:
      plugin: "nav2_bt_navigator::NavigateToPoseNavigator"
    # 下列名字与 navigate.xml 写入黑板的两个错误码对应。
    error_code_names: ["compute_path_error_code", "follow_path_error_code"]

behavior_server:
  ros__parameters:
    use_sim_time: true
    local_frame: odom
    global_frame: map
    robot_base_frame: base_footprint
    # 只加载树中用到的等待动作，运动仍由 controller_server 负责。
    behavior_plugins: ["wait"]
    wait:
      plugin: "nav2_behaviors::Wait"

# 模块作用总结
# bt_navigator 接收 /goal_pose 或 /navigate_to_pose 目标，按 XML 执行导航。
# behavior_server 提供 /wait，供恢复分支调用。
```

## 4. 修改 launch/planner.launch.py 与 launch/follow.launch.py

`use_bt` 是给第八步用的内部开关，默认 false。直接启动第六、七步时，原来的 C++ 客户端仍然生效。

**在 planner.launch.py** 把 `from launch.conditions import IfCondition` 这一行替换成下面一行。

```python
from launch.conditions import IfCondition, UnlessCondition
```

**在 follow.launch.py** 的 import 区域新增一行。

```python
from launch.conditions import UnlessCondition
```

**两个文件都要做**。在各自的 `DeclareLaunchArgument('gui', ...)` 上面插入一行。

```python
        DeclareLaunchArgument('use_bt', default_value='false', choices=['true', 'false']),
```

**共三处**。在两个文件各自的 `manager = Node(` 下面，以及 planner.launch.py 的 `client = Node(` 下面都插入同一行。

```python
        condition=UnlessCondition(LaunchConfiguration('use_bt')),
```

`UnlessCondition` 表示参数为 false 才启动这个节点。第八步只让 bt_navigator 接收目标，统一激活五个导航节点。

**最后只改 follow.launch.py**。在 `'follow_path': 'true',` 下面插入一行，把开关传给 planner.launch.py。

```python
            'use_bt': LaunchConfiguration('use_bt'),
```

## 5. 新建 launch/navigation.launch.py，整段复制

先看 `base` 传入的 use_bt，再看 `navigator` 如何用 default_nav_to_pose_bt_xml 找到刚写的树。
`node_names` 决定生命周期管理器的激活顺序，确保导航器需要的服务先就绪。

```python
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
```

## 6. 在 package.xml 声明运行依赖

在已有 `<depend>nav_msgs</depend>` 的上方插入下面三行。

```xml
  <exec_depend>nav2_bt_navigator</exec_depend>
  <exec_depend>nav2_behavior_tree</exec_depend>
  <exec_depend>nav2_behaviors</exec_depend>
```

本节没有新增 C++ 可执行文件，原有 CMakeLists.txt 已安装 config 和 launch 两个目录。
当前工作区额外安装了教程和实验脚本。只复刻导航功能时无需改 CMakeLists.txt。

## 7. 编译与检查

复刻后在新终端运行这一整行，再回到第 1 节。

```bash
cd ~/workspace/training_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select training_navigation
```

另开一个终端。先看谁接收 /goal_pose，再看路径的发布频率。最后一条要在机器人行驶时观察，用 Ctrl+C 结束查询。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 topic info /goal_pose --verbose
ros2 action info /navigate_to_pose
ros2 topic hz /plan
```

第八步应只有 bt_navigator 接收 /goal_pose。若还出现 plan_goal，请关闭并行运行的旧仿真。
把目标放到固定挡杆中心 (3.60, 0.90)，本机测试会执行三次等待后返回 208，表示没有可用路径。
运行失败时 RViz 可能保留旧绿线。判断能否继续走请看本次 Action 结果和底盘反馈。

## 8. 可选实验，临时封路后自动继续行驶

使用专用终端和默认空载入口。先关闭旧仿真。三个新终端都要设置同样的 ROS 域和 Gazebo 分区。
从第七步的副本复刻时，先将 [temporary_barrier.sh](demo/temporary_barrier.sh) 另存为 demo/temporary_barrier.sh。
只使用当前工作区时脚本已经就位。

**终端一** 启动练习场地。默认 RViz 窗口会打开。

```bash
source ~/workspace/training_ws/install/setup.bash
export ROS_DOMAIN_ID=96 GZ_PARTITION=training_b2_demo
ros2 launch training_navigation navigation.launch.py run_directory:="$HOME/.ros/training_b2_demo"
```

**终端二** 等终端一中的导航器激活，运行脚本。看到“正在等第一条 /plan”后等两秒再发目标。

```bash
source ~/workspace/training_ws/install/setup.bash
export ROS_DOMAIN_ID=96 GZ_PARTITION=training_b2_demo
bash ~/workspace/training_ws/src/training_navigation/demo/temporary_barrier.sh
```

**终端三** 只发送一次目标。实验过程中无需再点 RViz。

```bash
source ~/workspace/training_ws/install/setup.bash
export ROS_DOMAIN_ID=96 GZ_PARTITION=training_b2_demo
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 4.85, y: 1.35}, orientation: {w: 1.0}}}}"
```

脚本收到第一条路线后，在两排物资之间生成临时障碍，约 3 秒后移除。它只改变这次仿真中的场景。
可以在终端一看到取消跟踪、重置两张图、Running wait 和后续的重新跟踪。脚本按系统时间运行，仿真负载会影响时序。
本实验从入口重新启动后做一次，下一次重新启动场地。不要在车辆已经进入物资区时运行。

![临时封路时实测的里程计前进速度](rviz/navigation_recovery.png)

这张图取自一次临时封路测试。横轴是记录开始后的实际时间，纵轴是 /diff_drive_controller/odom 的前进速度。
车先停稳，再继续跟踪。最后通过挡杆并到达右上方目标。仅使用 Gazebo 真值事后核对通行和停车位置。
