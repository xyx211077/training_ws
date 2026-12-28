# B2.1 第七步 · 从规划路径到车轮转动

已经编译好，直接运行看第 1 节。复刻时从第六步的副本开始，依次复制第 2 至 7 节。
路径相对于 `~/workspace/training_ws/src/training_navigation`。只有 bash 代码块在终端执行。

## 1. 先看一次实际运行

关闭上一个场地仿真，在终端一执行下面两行。默认 Gazebo 在后台运行。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation follow.launch.py
```

等车身和彩色地图都出现。终端二先检查两个服务的生命周期，均应为 `active [3]`。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
```

保持终端一运行。在终端二粘贴这一整行，仿真车会开往第六步的右上方归位区。

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 4.85, y: 1.35}, orientation: {w: 1.0}}}"
```

也可以在 RViz 用 **2D Goal Pose** 在空地按下并拖动，松开后开始规划和行驶。
一次只处理一个目标，行驶中再次点击会被忽略。要结束整场仿真，在终端一按 Ctrl+C。

![空载机器人通过挡杆](rviz/follow_gap.png)

看终端一依次出现「规划成功」「控制器已接受路径」「剩余路径约 …」「跟踪成功」。
剩余路径显示 0 时车仍可能正在调整朝向。绿色线是规划路径，车身图标由定位结果更新。

![停车后 RViz 的定位结果](rviz/follow_end.png)

## 2. 新建 config/controller.yaml，整段复制

先分清两个控制器。Nav2 的 `controller_server` 根据路径和当前位置反复计算车速。
A 部分的 `diff_drive_controller` 把速度换成左右轮的转速，并从轮子反馈估计运动。

```yaml
controller_server:
  ros__parameters:
    use_sim_time: true
    controller_frequency: 20.0
    # 与 A 部分的差速底盘对接。速度带时间戳，里程计提供运动反馈。
    enable_stamped_cmd_vel: true
    odom_topic: /diff_drive_controller/odom

    controller_plugins: ["FollowPath"]
    goal_checker_plugins: ["goal_checker"]
    progress_checker_plugins: ["progress_checker"]

    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
      # 差速底盘上限 0.40 m/s。先慢速空载测试，沿路径看前方约 0.35 m。
      desired_linear_vel: 0.25
      use_velocity_scaled_lookahead_dist: false
      lookahead_dist: 0.35
      use_collision_detection: true
      # 使用局部图的膨胀代价减速，衰减系数与 costmaps.yaml 保持一致。
      use_cost_regulated_linear_velocity_scaling: true
      inflation_cost_scaling_factor: 8.0
      cost_scaling_dist: 0.35
      regulated_linear_scaling_min_speed: 0.08
      use_rotate_to_heading: true
      rotate_to_heading_angular_vel: 0.60
      max_angular_accel: 1.5

    goal_checker:
      plugin: "nav2_controller::SimpleGoalChecker"
      # 进入终点附近后，允许原地调整朝向。单位分别为米和弧度。
      xy_goal_tolerance: 0.08
      yaw_goal_tolerance: 0.12
      stateful: true

    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      # 持续 12 秒没移出半径 0.10 m 的范围，判断为没有进展。
      required_movement_radius: 0.10
      movement_time_allowance: 12.0

# 模块作用总结
# 纯追踪控制器沿路径选取前方目标，结合局部代价地图计算车速和转向。
# 两个检查器分别判断是否到达、是否卡住。参数是空载仿真的调试初值。
```

| 参数 | 为什么这样填 |
| --- | --- |
| enable_stamped_cmd_vel | A 部分底盘订阅 TwistStamped，速度指令需要带时间戳 |
| controller_frequency | 每个仿真秒计划计算 20 次速度，底盘的 100 Hz 是另一个更新循环 |
| desired_linear_vel | A 部分 controllers.yaml 上限为 0.40 m/s，这里以 0.25 m/s 空载试跑 |
| lookahead_dist | 沿路径找前方约 35 cm 的点，点在左边就向左转。这是跟踪用的参考点，会随车移动 |
| inflation_cost_scaling_factor | 与 costmaps.yaml 的 cost_scaling_factor 同为 8.0，帮助控制器根据代价估计与障碍的距离 |
| xy_goal_tolerance、yaw_goal_tolerance | 本次到达判据为位置 8 cm、朝向约 7°。stateful 允许先满足位置条件再调方向。实际停车误差还受定位误差、制动影响 |

插件类名可在本机 `/opt/ros/jazzy/share/nav2_regulated_pure_pursuit_controller/` 和
`/opt/ros/jazzy/share/nav2_controller/` 下的插件 XML 里查到。速度、前视距离和到达容差是调试初值。

## 3. 替换 src/plan_goal.cpp，依次粘贴以下四段

如果本地有额外改动，先另存副本。以下四段共同构成一个完整文件，每段之间留一行空行。

### 第一段，建立两个 Action 客户端

`client_` 向规划器要路径，`follower_` 把路径交给控制器。
`declare_parameter` 的第二个参数是默认值。第六步默认 false，第七步启动时传入 true。

```cpp
#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Pose = geometry_msgs::msg::PoseStamped;
using Plan = nav2_msgs::action::ComputePathToPose;
using Follow = nav2_msgs::action::FollowPath;
using PlanHandle = rclcpp_action::ClientGoalHandle<Plan>;
using FollowHandle = rclcpp_action::ClientGoalHandle<Follow>;

class PlanGoal : public rclcpp::Node
{
public:
  PlanGoal() : Node("plan_goal")
  {
    // 第六步默认只画线。第七步额外建立跟踪客户端。
    follow_path_ = declare_parameter<bool>("follow_path", false);
    client_ = rclcpp_action::create_client<Plan>(this, "/compute_path_to_pose");
    if (follow_path_) {
      follower_ = rclcpp_action::create_client<Follow>(this, "/follow_path");
      RCLCPP_INFO(get_logger(), "已开启跟踪，选点后仿真底盘会移动");
    }
    subscription_ = create_subscription<Pose>(
      "/goal_pose", 1, [this](const Pose & pose) {request_plan(pose);});
  }
```

### 第二段，只有规划成功且路径非空才请求跟踪

重点看 `request_follow(result.path)`。规划结果里已经有一整条路径，
所以这里直接传给下一个函数。RViz 通过 /plan 画线，代码不用再订阅它。
`busy_` 从发出请求到任务结束一直为 true，防止两个目标同时控制底盘。

```cpp
private:
  void request_plan(const Pose & pose)
  {
    // 只处理一个目标，避免行驶中误点覆盖当前任务。
    if (busy_) {
      RCLCPP_WARN(get_logger(), "任务进行中，已忽略新目标，请等本次任务结束");
      return;
    }
    if (!client_->action_server_is_ready() ||
      (follow_path_ && !follower_->action_server_is_ready()))
    {
      RCLCPP_WARN(get_logger(), "服务还未就绪，请等待节点激活后重新选点");
      return;
    }

    Plan::Goal request;
    request.goal = pose;
    request.use_start = false;
    request.planner_id = "GridBased";

    rclcpp_action::Client<Plan>::SendGoalOptions options;
    options.goal_response_callback = [this](PlanHandle::SharedPtr handle) {
        if (!handle) {
          busy_ = false;
          RCLCPP_WARN(get_logger(), "规划请求被拒绝，请确认 planner_server 已激活");
        }
      };
    options.result_callback = [this](const PlanHandle::WrappedResult & reply) {
        const auto & result = *reply.result;
        if (reply.code != rclcpp_action::ResultCode::SUCCEEDED || result.path.poses.empty()) {
          busy_ = false;
          if (result.error_code == Plan::Result::NO_VALID_PATH) {
            RCLCPP_WARN(get_logger(), "找不到可行路径（208），请在空地上重新选点");
          } else {
            RCLCPP_WARN(get_logger(), "规划失败，错误码 %u %s",
              static_cast<unsigned>(result.error_code), result.error_msg.c_str());
          }
          return;
        }

        const auto & end = result.path.poses.back().pose.position;
        RCLCPP_INFO(get_logger(), "规划成功，共 %zu 个路径点，终点 (%.2f, %.2f)",
          result.path.poses.size(), end.x, end.y);
        // 两个 Action 的连接点。把本次规划的结果直接传给控制器。
        if (follow_path_) {
          request_follow(result.path);
        } else {
          busy_ = false;
        }
      };
    busy_ = true;
    client_->async_send_goal(request, options);
  }
```

### 第三段，把路径装进 FollowPath 请求

`const nav_msgs::msg::Path &` 表示函数以只读引用接收整条路径。
`request.path = path` 再把路径复制到新请求中。三个 id 与第 2 节的三个插件名称一一对应。
三个回调依次处理接受或拒绝、行驶反馈、最终结果。最后一行发送异步请求。

```cpp
  void request_follow(const nav_msgs::msg::Path & path)
  {
    // 路径包含按顺序排列的位姿。三个名字分别对应 controller.yaml 的插件。
    Follow::Goal request;
    request.path = path;
    request.controller_id = "FollowPath";
    request.goal_checker_id = "goal_checker";
    request.progress_checker_id = "progress_checker";

    rclcpp_action::Client<Follow>::SendGoalOptions options;
    options.goal_response_callback = [this](FollowHandle::SharedPtr handle) {
        if (!handle) {
          busy_ = false;
          RCLCPP_WARN(get_logger(), "跟踪请求被拒绝，请确认 controller_server 已激活");
        } else {
          RCLCPP_INFO(get_logger(), "控制器已接受路径，开始跟踪");
        }
      };
    // 控制器持续反馈，每隔约两秒打印一次，方便观察剩余路程。
    options.feedback_callback = [this](
      FollowHandle::SharedPtr, const std::shared_ptr<const Follow::Feedback> feedback) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "剩余路径约 %.2f m", feedback->distance_to_goal);
      };
    options.result_callback = [this](const FollowHandle::WrappedResult & reply) {
        busy_ = false;
        if (reply.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "跟踪成功，已满足到达条件");
        } else {
          RCLCPP_WARN(get_logger(), "跟踪未完成，错误码 %u %s",
            static_cast<unsigned>(reply.result->error_code), reply.result->error_msg.c_str());
        }
      };
    follower_->async_send_goal(request, options);
  }
```

### 第四段，保存成员变量并启动节点

`spin` 持续处理消息和回调。等待控制器结果时，节点仍能收到进度反馈。

```cpp
  bool follow_path_;
  bool busy_ = false;
  rclcpp_action::Client<Plan>::SharedPtr client_;
  rclcpp_action::Client<Follow>::SharedPtr follower_;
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
// 收到 /goal_pose 后请求规划。第六步到此结束，第七步将成功返回的路径交给 /follow_path。
// 控制器负责发送速度，客户端只接收进度与结果。任务结束之前忽略新的目标。
```

## 4. 修改 package.xml

在 `<depend>geometry_msgs</depend>` 上方插入以下三行。前两个包由启动文件和 YAML 在运行时使用。
C++ 直接引用 nav_msgs 的 Path，所以声明编译和运行依赖。

```xml
  <exec_depend>nav2_controller</exec_depend>
  <exec_depend>nav2_regulated_pure_pursuit_controller</exec_depend>
  <depend>nav_msgs</depend>
```

## 5. 修改 CMakeLists.txt

在 `find_package(nav2_msgs REQUIRED)` 下面插入一行。

```cmake
find_package(nav_msgs REQUIRED)
```

把原来的 `ament_target_dependencies(plan_goal ...)` 整行替换为下面这行。

```cmake
ament_target_dependencies(plan_goal rclcpp rclcpp_action geometry_msgs nav2_msgs nav_msgs)
```

程序名仍为 plan_goal，原来的 install 已经会安装 launch 和 config 两个目录。

## 6. 修改 launch/planner.launch.py

找到 `client = Node(` 这一段，从该行到它对应的右括号整体替换为下面代码。保留后面的 viewer。

```python
    client = Node(
        package='training_navigation',
        executable='plan_goal',
        parameters=[{
            'use_sim_time': True,
            'follow_path': LaunchConfiguration('follow_path'),
        }],
        output='screen',
    )
```

找到 `return LaunchDescription([`，在下一行插入下面这一行，保留原有的 gui 等参数。

```python
        DeclareLaunchArgument('follow_path', default_value='false', choices=['true', 'false']),
```

第一处把参数交给 C++，第二处声明启动参数并设置默认值。单独启动 planner.launch.py 仍然只画线。

## 7. 新建 launch/follow.launch.py，整段复制

`planning` 启动第六步并打开跟踪开关。`controller` 创建局部代价地图，`manager` 负责激活控制器。
`remappings` 的左边是 Nav2 发布的速度话题名，右边是底盘实际订阅的话题名。
重映射只改变名称，消息类型通过第 2 节的 enable_stamped_cmd_vel 对齐。

```python
"""B2.1 第七步，选择目标后让仿真底盘跟踪规划路径。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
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
# 复用第六步入口并打开跟踪开关，启动控制器及其生命周期管理器。
# 收到目标并规划成功后，控制器通过重映射向差速底盘发送速度。
```

## 8. 复刻后编译和排查

在新终端复制这一行。看到包成功编译后回到第 1 节。

```bash
cd ~/workspace/training_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select training_navigation
```

终端二还可以逐行执行以下命令。最后一行会等待下一条速度指令，建议在车行驶时运行。

```bash
ros2 interface show nav2_msgs/action/FollowPath
ros2 param get /plan_goal follow_path
ros2 topic info /diff_drive_controller/cmd_vel --verbose
ros2 topic echo /diff_drive_controller/cmd_vel --once
```

- 有路线但车不动，先确认开关为 True，速度话题是 TwistStamped，发布者为 controller_server，订阅者为 diff_drive_controller。
- 报 208 表示规划失败。请在空地重新选点。此时 RViz 可能还显示上一条路线。
- 跟踪失败时查看 controller_server 附近的日志。105 代表未取得足够进展，106 代表没有有效控制指令。
- 本步只规划一次。局部图参与调速和碰撞检查，路被堵住时可能停下或失败。自动重规划、恢复和带货轮廓留到后续。
