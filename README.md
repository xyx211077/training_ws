# 四轮移动机械臂 · ROS 2 控制与自主搬运

[公共题操作与限位](src/training_control/README.md) · [场地导航](src/training_navigation/NAVIGATION_GUIDE.md) · [四箱算法](src/training_mission/README.md) · [逐轮代码差异](docs/算法差异.md) · [实测数据](docs/实测记录.csv)

本工程完成公共题 A 和自主导航方向 B2 的实现。A 用官方控制器操作四轮底盘与四轴机械臂。B2.1 用 Nav2 在默认场地定位、规划和跟踪。B2.2 用任务行为树、激光雷达围墙匹配和轮式里程计，按已知坐标搬运前排四箱。四箱路线针对默认场地，未实现动态障碍重规划或视觉分类。

## 仿真演示

**[下载演示视频（MP4，2 分 44 秒）](https://raw.githubusercontent.com/xyx211077/training_ws/main/media/simulation.mp4)** · [仓库内的视频文件](media/simulation.mp4) · [本次运行日志摘录](media/results.txt)

| 起始时间 | 演示内容 |
|---|---|
| 00:03 | A2 官方键盘前进、后退、左右转向、主动停车与停发制动 |
| 00:18 | A3 机械臂接近、保持、空载抬升及执行结果 |
| 00:30 | A4 工具箱密封与离地 |
| 00:41 | B2.1 默认场地从入口避障、穿过挡杆、到达指定目标 |
| 01:14 | B2.2 连续录制四箱任务，按食品、药品、工具、仪器顺序取放 |
| 02:39 | 过杆次数、释放计时与底面边距 |

视频为五次独立 Gazebo 仿真的实录，切换项目时省略启动等待，四箱任务从首次执行前到验收结束连续播放。字幕由同次运行的键盘输入、[观察器](tools/observe.py)采样和任务日志按时间对齐。A2 速度按线速度（m/s）和角速度（rad/s）排列。B2.2 计时以任务日志为准，本次为 **80.132 仿真秒**，四箱归位，底盘过杆 7 次、物资过杆 4 次。

## 从源码复现

使用 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、Bash、系统 Python 3。先安装 Jazzy 桌面环境、colcon 和 rosdep。新电脑只在尚未初始化 rosdep 时执行 `sudo rosdep init`。首次克隆时执行下面三行。已有源码可直接进入仓库根目录。

```bash
mkdir -p ~/workspace
cd ~/workspace
git clone https://github.com/xyx211077/training_ws.git
```

用新终端，避免加载其他练习工作区。

```bash
cd ~/workspace/training_ws
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install --parallel-workers 2
source install/local_setup.bash
```

构建成功应显示 6 个包完成。以后改动 C++ 代码时，用新终端重新构建即可，已安装的依赖无需重复安装。

```bash
cd ~/workspace/training_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --parallel-workers 2
source install/local_setup.bash
```

### A1 检查工作区

```bash
cd ~/workspace/training_ws
source install/setup.bash
colcon list
ros2 pkg prefix --share training_control
ros2 pkg executables training_control
```

依次核对六个源码包、`training_control` 的安装路径和 `training_control arm_control` 可执行程序。四箱验收需要 Gazebo 的 Python 绑定与 PyYAML，可在加载环境后运行 `python3 -c 'import gz.transport13, gz.msgs10.pose_v_pb2, yaml'` 检查。

## 分终端演示

每个终端单独复制对应的命令块。`cd` 进入项目目录，`source install/setup.bash` 加载构建时记录的 ROS 2 环境和本工作区。若工程放在其他目录，请相应修改 `cd` 那一行。

**一次只开一套仿真。** 换项目时，先在键盘和观察终端按 Ctrl+C，再回到启动仿真的终端按 Ctrl+C，等 Gazebo 退出后再开始下一项。

### A2 键盘控制底盘

**终端一 · 启动 Gazebo 和控制器**，等机器人出现，保持这个终端运行。

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 launch training_control control.launch.py
```

**终端二 · 先检查控制器和接口**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

- `joint_state_broadcaster`、`diff_drive_controller`、`arm_controller` 都应显示 `active`。
- 在 `command interfaces` 下找四个车轮的 `velocity` 和四个机械臂关节的 `position`，这八项应显示 `claimed`。另外两行 `diff_drive_controller/linear/velocity` 和 `diff_drive_controller/angular/velocity` 显示 `unclaimed` 属于正常情况。

如果还在加载，稍等后重新执行上面两条 `ros2 control` 命令。确认状态正常后，在**终端二**继续运行下面这条命令，看里程计反馈。`linear.x` 表示前后速度，`angular.z` 表示转向角速度。

```bash
ros2 topic echo /diff_drive_controller/odom --field twist.twist --flow-style
```

**终端三 · 运行官方键盘节点**，等按键说明出现，再在这个终端按键。

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -r cmd_vel:=/diff_drive_controller/cmd_vel
```

1. 依次短按 `i` 前进、`k` 停车、`,` 后退、`k` 停车，再用 `j` 左转、`l` 右转。观察终端二中相应速度的正负变化。
2. 按 `k` 等车停稳，再轻按一次 `l` 就松手。保持键盘程序运行，不再按键。超过 0.5 个仿真秒没有新指令，控制器开始制动，角速度逐渐回到零附近。
3. 核对四轮反馈时，在终端二按 Ctrl+C，再执行下面这条命令。切回终端三短按 `i`，在终端二按相同下标对照 `name` 和 `velocity`，找到四个带 `wheel_joint` 的关节。

```bash
ros2 topic echo /joint_states
```

要单看限速后的指令，先在终端二按 Ctrl+C，再运行下面这条命令，重复一次松手实验。`cmd_vel_out` 是控制器输出，`odom` 是根据轮子位置反馈估计的车速。

```bash
ros2 topic echo /diff_drive_controller/cmd_vel_out --field twist --flow-style
```

### A3 机械臂轨迹

**终端一 · 启动固定取货工位**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 launch training_control control.launch.py spawn:=pickup
```

**终端二 · 确认三个控制器都处于 `active`，观察四个关节的实际角度**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 control list_controllers
```

看到三个 `active` 后，在同一终端执行下面的命令。

```bash
ros2 topic echo /arm_controller/controller_state --field feedback.positions
```

**终端三 · 从 YAML 读取目标并发送轨迹**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory --stdin < src/training_control/config/arm_demo.goal.yaml
```

第 3 秒到箱子上方，第 5 秒接近顶面，第 6 秒结束保持，第 8 秒空载抬回。检查终端三最后是否同时出现 `SUCCEEDED` 和 `error_code: 0`。要对比目标、反馈和误差，可在终端二停止连续输出，再在运动中执行 `ros2 topic echo /arm_controller/controller_state --once`，看 `reference`、`feedback` 和 `error`。

对照[模型限位](src/training_description/urdf/platform.xacro)和[轨迹目标](src/training_control/config/arm_demo.goal.yaml)核对四个关节的角度。

### A4 吸盘取货

**终端一 · 关闭上一轮仿真后重新启动固定工位**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 launch training_control control.launch.py spawn:=pickup
```

**终端二 · 检查控制器并订阅密封状态**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 control list_controllers
ros2 topic echo /suction/sealed std_msgs/msg/Bool --qos-durability transient_local --qos-reliability reliable
```

等三个控制器均为 `active`，新工位应先显示 `data: false`。密封状态只在初始化和变化时发布，等待期间没有连续输出是正常的。

**终端三 · 运行吸取程序**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 run training_control arm_control
```

观察终端二是否变为 `data: true`，终端三是否报告抬升成功，再从 Gazebo 侧面确认箱底离地。程序会保持吸附，退出客户端不会自动关闭吸盘。演示结束后关闭本轮仿真。

### B2.1 场地导航

**终端一 · 启动导航、Gazebo 和 RViz**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 launch training_navigation navigation.launch.py gui:=true
```

去掉 `gui:=true` 可只显示 RViz。无窗口运行时再加 `rviz:=false`。

**终端二 · 检查导航是否就绪**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 lifecycle get /bt_navigator
```

如果还没激活，稍等后重试最后一行。看到 `active [3]` 后，在同一终端发送目标。

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{pose: {header: {frame_id: map}, pose: {position: {x: 4.85, y: 1.35}, orientation: {w: 1.0}}}}'
```

目标位于 map 坐标系的 (4.85, 1.35)，朝向 +X。在 RViz 观察规划路径、避障和穿过两杆的过程，在终端二核对 `SUCCEEDED`。也可在已加载工作区的第三个终端运行 `ros2 run tf2_ros tf2_echo map base_footprint` 查看估计位姿。

**可选单箱练习**　重新启动一轮导航，等导航激活后，在终端二只执行下面的取货程序。它会导航到观察点、深度对位并抬升，不含送货环节。

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 run training_mission pickup
```

### B2.2 四箱搬运

先关闭其他仿真。四箱任务会自动驾驶，运行期间不要再发键盘、轨迹或吸盘指令。

**终端一 · 先启动独立验收**，等待数据时可能没有输出，保持运行并立即准备终端二。

```bash
cd ~/workspace/training_ws
source install/setup.bash
python3 src/training_mission/test/check_zones.py --watch
```

**终端二 · 从默认入口启动四箱任务**

```bash
cd ~/workspace/training_ws
source install/setup.bash
ros2 launch training_mission delivery.launch.py
```

1. 依次搬运食品、药品、工具、仪器。终端二打印四次释放的累计用时，最后一条就是从首次执行行为树到第四次确认释放的仿真时长。
2. 保留仿真，等终端一给出归位 4/4、底盘过杆 7 次、物资过杆 4 次和通道检查通过。验收最长等待 300 秒。项目的 `check_zones.py` 独立读取 Gazebo 位姿，核对过杆、落稳和底面四角，不参与驾驶。
3. 如果忘了提前启动验收，可在仿真仍运行时另开终端执行下面的命令，只复查最终落点。要核实全程过杆，需要从头再跑一次。

```bash
cd ~/workspace/training_ws
source install/setup.bash
python3 src/training_mission/test/check_zones.py
```

历史三轮固定参数复测为 80.102、80.084、80.082 仿真秒，实际成绩取当场打印结果。另一次复测曾触发保护停车，随后将超时和两类反馈过期分别记录，后两轮成功。失败与成功均见实测数据。[轨迹回放](src/training_mission/delivery.gif) 由仿真数据绘制。

## 六包与运行架构

![三种入口和共用执行层](docs/assets/架构图.png)

[矢量图](docs/assets/架构图.svg) · [发放时的说明](docs/原始场地说明.md)

| 包 | 职责和阅读入口 |
|---|---|
| [training_description](src/training_description/urdf/platform.xacro) | 发放的车身、轮组、关节、末端与传感器模型 |
| [training_sim](src/training_sim/training_sim/field.py) | 场地、物资、地图生成和 [吸盘插件](src/training_sim/src/suction_system.cpp) |
| [training_bringup](src/training_bringup/launch/sim.launch.py) | 展开 Xacro、启动 Gazebo、时钟和传感器桥、生成机器人 |
| [training_control](src/training_control/README.md) | 增加控制接口和控制器配置，启动公共仿真，执行 A4 |
| [training_navigation](src/training_navigation/NAVIGATION_GUIDE.md) | 点云、AMCL、双地图、Nav2 规划、跟踪与恢复 |
| [training_mission](src/training_mission/README.md) | 单箱练习、四箱行为树、定位、路线控制与独立验收 |

原始说明中“同目录”的许可证和来源文件仍在项目根目录。原始场地说明只描述发放入口，单独启动 `training_bringup` 默认没有添加控制接口。

## 依赖、资源与开发说明

- 发放工程提供场地、机器人、吸盘和仿真入口。模型参考 Linorobot2 和 ROBOTIS OpenMANIPULATOR-X，保留 [NOTICE](NOTICE) 和 [LICENSE](LICENSE)。新增实现包括控制接入、抓取状态机、导航配置、任务树、路线控制及验收工具。
- 使用 ROS 2 Jazzy 的 rclcpp、rclpy、launch、Xacro、TF2、ros_gz、gz_ros2_control、ros2_control 与官方控制器、teleop_twist_keyboard、pointcloud_to_laserscan、Nav2、BehaviorTree.CPP、RViz2。具体依赖见六包的 package.xml。A*、AMCL 和 RPP 使用现成实现。
- OpenAI Codex 辅助了代码编写、关节姿态计算、配置与路线调试、仿真测试、记录整理和文档制作。
