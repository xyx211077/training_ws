# training_control

`training_control` 通过 `ros2_control` 把四个车轮和四个机械臂关节接入 Gazebo Harmonic。
底盘可用官方键盘节点遥控，机械臂可用 [A3 轨迹示例](config/arm_demo.goal.yaml) 演示接近和空载抬升。

## 当前提供的内容

- `urdf/training_robot_control.urdf.xacro`
  - 复用 `training_description` 的完整机器人模型
  - 为四个轮关节声明 `velocity` 命令接口
  - 为四个轮关节声明 `position`、`velocity` 状态接口
  - 为四个臂关节声明 `position` 命令接口以及位置、速度状态接口
  - 加载 `gz_ros2_control` 的 Gazebo 系统插件
- `config/controllers.yaml`
  - `joint_state_broadcaster`
  - `diff_drive_controller`
  - `arm_controller` 使用官方 `joint_trajectory_controller`
  - 轮半径、轮距、里程计、限速和命令超时参数
- `launch/control.launch.py`
  - 启动发放的搬运场地
  - 使用本包的控制模型
  - 关节广播器的 spawner 退出后，启动底盘和机械臂的 spawner
- `src/arm_control.cpp`
  - 通过两段轨迹、吸盘开关服务和密封反馈完成一次定点抓取

## 环境与依赖

使用 Ubuntu 24.04、ROS 2 Jazzy 和 Gazebo Harmonic。除发放工作区已有依赖外，
安装控制器与命令行工具：

```bash
sudo apt update
sudo apt install \
  ros-jazzy-gz-ros2-control \
  ros-jazzy-controller-manager \
  ros-jazzy-diff-drive-controller \
  ros-jazzy-joint-state-broadcaster \
  ros-jazzy-joint-trajectory-controller \
  ros-jazzy-ros2controlcli \
  ros-jazzy-teleop-twist-keyboard
```

也可以在工作区根目录通过 `rosdep` 根据 `package.xml` 安装：

```bash
cd ~/workspace/training_ws
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

## 构建

在干净的终端中执行：

```bash
cd ~/workspace/training_ws

unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/local_setup.bash
```

## 启动

```bash
ros2 launch training_control control.launch.py
```

默认会打开 Gazebo GUI、关闭相机和雷达，并从入口启动机器人。其他参数与原
`training_bringup` 相同，例如：

```bash
ros2 launch training_control control.launch.py gui:=false
ros2 launch training_control control.launch.py spawn:=pickup
ros2 launch training_control control.launch.py sensors:=true
```

## 验证控制器

在另一个已加载工作区的终端中：

```bash
source /opt/ros/jazzy/setup.bash
source ~/workspace/training_ws/install/local_setup.bash

ros2 control list_controllers
```

预期 `joint_state_broadcaster`、`diff_drive_controller` 和 `arm_controller` 都显示为
`active`。

检查轮组状态和由轮组反馈计算的里程计：

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /diff_drive_controller/odom --once
```

`/joint_states` 应包含四个轮子和四个臂关节。`/diff_drive_controller/odom` 应包含
`odom` 到 `base_footprint` 的数据。

## 键盘控制

`diff_drive_controller` 在本版本 Jazzy 中使用带时间戳的
`geometry_msgs/msg/TwistStamped`。官方键盘节点必须启用 `stamped`，并跟随
仿真的 `/clock`：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p stamped:=true \
  -p use_sim_time:=true \
  -r cmd_vel:=/diff_drive_controller/cmd_vel
```

用 `i`、`,`、`j`、`l` 等键验证前进、后退、原地转向。松开或停止发送速度
命令超过 `0.5 s` 后，控制器会触发自动制动；受减速度限制，线速度和角速度
会在随后短时间内回到零。

控制器把命令限制在不超过 `0.40 m/s` 和 `1.20 rad/s`。当前参数是保守初
值；如果 `diff_drive_controller` 的实测旋转量与轮距不一致，再调整
`wheel_separation_multiplier`，不要同时改动多个校正参数。

## A3 机械臂轨迹

在新启动的 `spawn:=pickup` 仿真中保持底盘静止。确认 `arm_controller` 为
`active` 后，在另一个已加载环境的终端发送轨迹。单独演示 A3 时保持吸盘关闭。

### 命令行读取 YAML

```bash
cd ~/workspace/training_ws
ros2 action list -t
ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory --stdin < src/training_control/config/arm_demo.goal.yaml
```

`joint_names` 决定每个角度的对应关节，`time_from_start` 是从整条轨迹开始计的仿真时间。
第 3 秒到物资上方，第 5 秒接近顶面，第 6 秒开始抬升，第 8 秒到达上方。
加 `--feedback` 可看执行中目标值和实际值。结束时检查 `SUCCEEDED` 和 `error_code: 0`。
可同时用 `ros2 run tf2_ros tf2_echo base_footprint suction_tip` 观察吸盘口相对底盘的位置。

## A4 自动抓取

在加载了工作空间的终端启动新的仿真，保持底盘静止、吸盘关闭。

```bash
ros2 launch training_control control.launch.py spawn:=pickup
```

在另一个已加载工作空间的终端确认三个控制器均为 `active` 后，运行 [arm_control.cpp](src/arm_control.cpp)。
运行期间请勿同时发送 A3 的 YAML 轨迹，以免打断当前动作。

```bash
ros2 control list_controllers
ros2 run training_control arm_control
```

第一段轨迹用 5 秒接近物资块。接近成功后，节点调用 `/suction/set` 并等待
服务确认和 `/suction/sealed` 为真。两者都收到后才发送第二段轨迹，用 2 秒抬升。
若等了 5 秒实际时间仍未确认吸附，节点会请求关闭吸盘并保持接近姿态。
启动时若已经吸住物资，节点不会发送轨迹。每次启动只尝试一次。

看到“抬升成功”后，观察物资块是否随末端离地。需要释放时在另一个终端运行下列命令，
物资块会从当前位置落下。

```bash
ros2 service call /suction/set std_srvs/srv/SetBool "{data: false}"
```

确认“未吸住”后按 Ctrl+C 退出。单独退出节点不会关闭仿真吸盘。

## 本阶段的边界

- 预设角度只用于固定抓取工位。A4 的角度写在 C++ 中，修改 A3 的 YAML 不会改变 A4。
- 抬升过程中丢失密封会报告失败，已发出的抬升轨迹仍可能继续执行。
- 此控制入口不启动定位、导航和任务行为树，方向题另有启动入口
- 里程计使用轮组位置反馈，不使用 Gazebo 世界真值

## 许可与来源

A3、A4 使用 ROS 2 官方 JointTrajectoryController 和 FollowJointTrajectory 接口。OpenAI Codex 辅助完成了预设关节角计算、抓取状态机编写与仿真验证。

本包中新增的配置与启动代码按 Apache-2.0 许可提供。机器人平台与场地来自
发放的 `training_ws`，其许可证和来源说明保留在
`training_ws/LICENSE` 与 `training_ws/NOTICE` 中，不因本包新增内容而改变。
