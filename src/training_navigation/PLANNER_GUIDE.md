# B2.1 第六步复刻指南 · 从目标点到一条路径

当前工作区已经完成本步。**直接运行请跳到第 8 节**。从第五步的副本开始复刻时，依次复制前七节。
相对路径都从 `~/workspace/training_ws/src/training_navigation` 开始。每段都标出了新建、插入或替换。
只把 bash 代码粘到终端。用 VS Code 打开本文，按 Ctrl+Shift+V 可以查看预览。

```text
RViz 选点或终端发消息
        ↓  /goal_pose             目标位置与朝向
    plan_goal.cpp
        ↓  /compute_path_to_pose  规划请求
    planner_server  ←  TF 当前位姿、全局代价地图、NavFn 插件
        ├─ Action 结果返回给 C++ 客户端，打印点数
        └─ /plan 发送给 RViz，画出整条路径
```

## 1. 新建 config/planner.yaml，整段复制

先让规划器知道用哪个算法。插件类名来自本机
`/opt/ros/jazzy/share/nav2_navfn_planner/global_planner_plugin.xml`。
`GridBased` 是配置里给这个插件取的名字。A* 会结合走过的代价与到终点的估计代价来选择优先搜索的格子。
第五步膨胀层让靠近障碍的格子代价更高，所以即使几何距离稍长，远离障碍的路线也可能更合适。

```yaml
planner_server:
  ros__parameters:
    use_sim_time: true
    # GridBased 是给插件起的名字，C++ 请求中的 planner_id 要和它一致。
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "nav2_navfn_planner::NavfnPlanner"
      use_astar: true
      allow_unknown: false
      # 目标点不可达时，尝试在附近 5 cm 内找终点。这是演示用初值。
      tolerance: 0.05

# 模块作用总结
# 让 Nav2 使用 NavFn 的 A* 搜索路径，避开标为未知的格子。
# tolerance 影响路径的终点选择，停车精度由后面的跟踪控制决定。
```

## 2. 修改 config/costmaps.yaml，只换开头

从第一行到原来的 `/**:` 这一行一起替换为下列三行。下面缩进的 `ros__parameters:` 及其余内容全部保留。

```yaml
# /*/* 匹配两段名字，例如 /global_costmap/global_costmap 和 /local_costmap/local_costmap。
# 这样共用参数不会传给只有一段名字的 /planner_server。
/*/*:
```

以前这个文件只给独立的代价地图进程用。现在规划器和它内部的地图会一起读取这个文件。
这里每个星号匹配一段名字，避免把地图的图层参数交给规划器本身。

## 3. 新建 src/plan_goal.cpp，从上到下分三次粘贴

### 第一段放在文件开头，先建立两个通信对象

`client_` 用来请求规划，`subscription_` 用来接收终点。
`[this]` 让回调可以调用本对象的成员函数，`pose` 是收到的消息。
这里的别名 `Pose` 指带坐标系和时间戳的 `PoseStamped`。

```cpp
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

// 给常用的长类型起别名。PoseStamped 同时包含坐标系、时间、位置和朝向。
using Pose = geometry_msgs::msg::PoseStamped;
using Plan = nav2_msgs::action::ComputePathToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<Plan>;

class PlanGoal : public rclcpp::Node
{
public:
  PlanGoal() : Node("plan_goal")
  {
    client_ = rclcpp_action::create_client<Plan>(this, "/compute_path_to_pose");
    // RViz 每次松开鼠标发布一条消息，收到后才执行 request_plan。
    subscription_ = create_subscription<Pose>(
      "/goal_pose", 1, [this](const Pose & pose) {request_plan(pose);});
  }
```

### 第二段接在第一段下面，把消息填进请求

`Plan` 是 Action 类型，`Plan::Goal` 是它的请求结构体。
`request.goal` 存终点，`use_start` 决定要不要使用请求里手填的起点。
设为 false 后就从 TF 读取车现在的位置。插件名对应第一节的 YAML。

```cpp
private:
  void request_plan(const Pose & pose)
  {
    if (!client_->action_server_is_ready()) {
      RCLCPP_WARN(get_logger(), "规划器还未就绪，请等地图和机器人出现后重新选点");
      return;
    }

    // 把收到的终点填进 Action。起点由规划器通过 TF 获取。
    Plan::Goal request;
    request.goal = pose;
    request.use_start = false;
    request.planner_id = "GridBased";
```

### 第三段继续追加，接收结果并启动节点

先设置两个回调，最后才调用 `async_send_goal`。
第一个回调检查服务器是否接受任务，第二个检查任务有没有成功。
`result.path.poses` 是按顺序排列的位姿数组，`size()` 读点数，`back()` 取最后一个点。
`spin` 让程序持续等待目标和结果。

```cpp
    // 发送后继续接收消息，等服务器回复时才执行对应的回调。
    rclcpp_action::Client<Plan>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        if (!handle) {
          RCLCPP_WARN(get_logger(), "请求被拒绝，请确认 planner_server 已激活");
        }
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & reply) {
        const auto & result = *reply.result;
        if (reply.code == rclcpp_action::ResultCode::SUCCEEDED && !result.path.poses.empty()) {
          const auto & end = result.path.poses.back().pose.position;
          RCLCPP_INFO(get_logger(), "规划成功，共 %zu 个路径点，终点 (%.2f, %.2f)",
            result.path.poses.size(), end.x, end.y);
        } else if (result.error_code == Plan::Result::NO_VALID_PATH) {
          RCLCPP_WARN(get_logger(), "找不到可行路径（208），请在空地上重新选点");
        } else {
          RCLCPP_WARN(get_logger(), "本次未得到路径，错误码 %u %s",
            static_cast<unsigned>(result.error_code), result.error_msg.c_str());
        }
      };
    client_->async_send_goal(request, options);
  }

  // 保存两个对象，让它们在节点运行期间一直有效。
  rclcpp_action::Client<Plan>::SharedPtr client_;
  rclcpp::Subscription<Pose>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlanGoal>());
  rclcpp::shutdown();
  return 0;
}

// 模块作用总结
// 订阅 /goal_pose，将目标交给 /compute_path_to_pose，收到结果后打印路径点数。
// planner_server 负责计算并发布 /plan，RViz 负责画线。这个节点不控制底盘。
```

## 4. 修改 package.xml，插入依赖

粘到已有的 `<depend>nav2_costmap_2d</depend>` 上方，已经有的依赖只保留一份。
前两个包提供运行时的规划器和插件。后三个包是 C++ 源码使用的消息与 Action 接口。

```xml
  <exec_depend>nav2_planner</exec_depend>
  <exec_depend>nav2_navfn_planner</exec_depend>
  <depend>geometry_msgs</depend>
  <depend>nav2_msgs</depend>
  <depend>rclcpp_action</depend>
```

## 5. 修改 CMakeLists.txt，两处改动

在 `find_package(ament_cmake REQUIRED)` 下面插入三行。

```cmake
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
```

找到原来只安装 costmap_node 的 `install(TARGETS costmap_node DESTINATION ...)` 一行，整行替换为下段。
这会编译 plan_goal，链接接口并将两个程序装进 ROS 2 能找到的目录。保留后面的目录安装和 ament_package()。

```cmake
add_executable(plan_goal src/plan_goal.cpp)
ament_target_dependencies(plan_goal rclcpp rclcpp_action geometry_msgs nav2_msgs)

install(TARGETS costmap_node plan_goal DESTINATION lib/${PROJECT_NAME})
```

## 6. 新建 launch/planner.launch.py，整段复制

保留第五步的 costmap.launch.py 供单独演示。以下代码沿用定位和含挡杆的地图，
在 `planner` 里传入两份配置。管理器按顺序激活地图服务器和规划器。
规划器内部管理全局图，本步还用不到局部图。

```python
"""B2.1 第六步，在 RViz 中选择目标，使用 Nav2 规划全局路径。"""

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
        package='training_navigation',
        executable='plan_goal',
        parameters=[{'use_sim_time': True}],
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
# 1. 复用仿真和 AMCL。定位读取 /map，全局代价地图读取含挡杆的 /planning_map。
# 2. planner_server 管理全局代价地图并加载 NavFn 插件。
# 3. plan_goal 接收目标并请求规划，RViz 显示 /plan。本步不发送底盘速度。
```

## 7. 新建 rviz/planner.rviz，整段复制

只需先读两处。Tools 里的 SetGoal 向 /goal_pose 发目标，Displays 里的 Path 从 /plan 收路线。
颜色、窗口大小和缩放比例属于显示设置。

```yaml
Panels:
  - Class: rviz_common/Displays
    Name: Displays
    Property Tree Widget:
      Expanded:
        - /Global Options1
      Splitter Ratio: 0.55
Visualization Manager:
  Class: ""
  Global Options:
    Fixed Frame: map
    Background Color: 27; 39; 55
    Frame Rate: 25
  Displays:
    # 显示底图、全局代价和最新一次成功规划的路径。
    - Class: rviz_default_plugins/Map
      Name: Planning Map
      Enabled: true
      Topic:
        Value: /planning_map
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        Depth: 1
      Draw Behind: true
      Alpha: 0.85
    - Class: rviz_default_plugins/Map
      Name: Global Costmap
      Enabled: true
      Color Scheme: costmap
      Topic:
        Value: /global_costmap/costmap
        Durability Policy: Transient Local
        Reliability Policy: Reliable
        Depth: 1
      Alpha: 0.80
    - Class: rviz_default_plugins/Path
      Name: Global Path
      Enabled: true
      Topic:
        Value: /plan
        Reliability Policy: Reliable
        Durability Policy: Volatile
        Depth: 1
      Line Style: Billboards
      Line Width: 0.04
      Color: 0; 140; 75
      Buffer Length: 1
      Offset:
        X: 0
        Y: 0
        Z: 0.04
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Durability Policy: Transient Local
        Reliability Policy: Reliable
    - Class: rviz_default_plugins/Polygon
      Name: Footprint
      Enabled: true
      Color: 0; 235; 132
      Topic:
        Value: /global_costmap/published_footprint
        Reliability Policy: Reliable
        Durability Policy: Volatile
  Enabled: true
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Measure
    - Class: rviz_default_plugins/SetGoal
      Topic: /goal_pose
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Target Frame: <Fixed Frame>
      Scale: 110
      X: 2.6
      Y: 0
Window Geometry:
  Width: 1280
  Height: 750

# 模块作用总结
# 用 2D Goal Pose 按下并拖动，发布 /goal_pose。深绿色线来自 /plan。
# 规划失败时可能保留上次成功的线，以终端中的本次结果为准。
```

## 8. 编译并验证

当前工作区已经编译。复刻后或修改过 C++ 时，在新终端执行下面这行。

```bash
cd ~/workspace/training_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select training_navigation
```

先在旧的仿真终端按 Ctrl+C。终端一复制下面两行，等 RViz 里出现车身和彩色代价地图。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation planner.launch.py
```

终端二复制下面两行。第二行是一条完整命令，可以从任意目录执行。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 4.85, y: 1.35}, orientation: {w: 1.0}}}"
```

场地配置 `training_sim/config/field.yaml` 给出的 `zone_x` 是 4.85，`zone_columns` 的第一项是 1.35。
这里选右上方归位区的中心作规划演示。只填 `w: 1.0` 时，四元数其余分量默认为零，表示朝向地图的 +X。
终端二只负责发消息，**规划结果看终端一**。

![实测从入口穿过挡杆中间的全局路径](rviz/planner_view.png)

也可以点击 RViz 顶部 **2D Goal Pose**，在空地按住左键，沿希望的车头方向拖动并松开。
终端一会打印路径点数。把终点放在挡杆中心，可能看到“找不到可行路径（208）”。
这时屏幕可能保留上次成功的线，换到空地重新选点。每次选点规划一次，底盘保持静止。

### 如果没有画线

用终端二逐行检查。前三个结果依次应为 active、True、/planning_map。最后一条会等待下一次规划，
这时再用鼠标选一次终点。收到的路径坐标系应为 map。

```bash
ros2 lifecycle get /planner_server
ros2 param get /planner_server GridBased.use_astar
ros2 param get /global_costmap/global_costmap static_layer.map_topic
ros2 topic echo /plan --once --field header
```

若想知道 C++ 字段从哪里来，运行 `ros2 interface show nav2_msgs/action/ComputePathToPose`。
第一段列出请求字段，第二段列出返回路径、耗时和错误码。208 对应 NO_VALID_PATH。
