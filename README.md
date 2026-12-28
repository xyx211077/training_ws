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
./demo build
./demo check
```

`./demo build` 重新加载 Jazzy，并执行 `colcon build --symlink-install --parallel-workers 2`。成功应看到 6 个包完成。`check` 列出 6 个安装路径和本项目可执行程序。只修改 C++ 后也要重新构建。若用压缩包传递时丢了执行位，先运行 `chmod +x demo`。脚本可直接 [查看](demo)，不修改个人 shell 设置。

使用原生 ROS 命令时，在**每个新终端**执行以下两行。演示脚本只给自己的子进程加载环境。独立验收依赖 Jazzy 的 Gazebo Python 绑定 `gz_transport_vendor`、`gz_msgs_vendor` 和 PyYAML，可在加载后用 `python3 -c 'import gz.transport13, gz.msgs10.pose_v_pb2, yaml'` 确认。

```bash
cd ~/workspace/training_ws
source install/setup.bash
```

## 选择一项演示

所有终端先进入 `training_ws`。每行代表一次独立仿真，换项目先 Ctrl+C 停掉操作端和仿真，等进程退出。启动后用 `./demo status` 核实控制器已激活。需要无窗口复测时，仿真命令加 `gui:=false`，导航另加 `rviz:=false`。

| 项目 | 先执行 | 再在另一终端执行 | 证据 |
|---|---|---|---|
| A2 底盘 | `./demo base` | `./demo keys`，第三终端 `./demo watch` | 键盘前后左右、主动停车与断指令停车，轮速和里程计 |
| A3 轨迹 | `./demo station` | `./demo arm` | 四关节状态、SUCCEEDED、error_code 为 0 |
| A4 吸取 | 重新 `./demo station` | `./demo grip` | 密封为真、箱子随末端离地 |
| B2.1 到点 | `./demo nav gui:=true` | 等导航激活后 `./demo goal` | RViz 路径、过杆、到点结果 |
| 单箱练习 | 重新 `./demo nav gui:=true` | 等导航激活后 `./demo pickup` | 到观察点、对位、吸取抬升 |
| B2.2 四箱 | **先** `./demo verify` | **再** `./demo delivery` | 释放计时、底盘过杆 7 次、箱子过杆 4 次、落稳 4/4 |

### 验收依据

- **A2** 等三个控制器均 active 后，在官方键盘终端用 i 前进、逗号后退、j 和 l 转向、k 停车。单独轻按一次 l 后松手，不按 k，观察最后一条指令的年龄超过 0.5 仿真秒后速度逐渐归零。用 `ros2 topic echo /joint_states --once` 核对四轮反馈，`./demo watch` 同步显示前轮、限速输出和里程计。
- **A3 和 A4** 分别使用两个全新的固定工位。A3 观察第 3、5、6、8 秒的轨迹与结果，对照[模型限位](src/training_description/urdf/platform.xacro)和[目标角度](src/training_control/config/arm_demo.goal.yaml)。A4 观察 /suction/sealed 变为真、抬升成功和箱底离地。
- **B2.1** 等 `ros2 lifecycle get /bt_navigator` 返回 active，再启动目标。目标位于 map 的 (4.85, 1.35)，在 RViz 观察绕障、过杆和到点，等待最终 SUCCEEDED。
- **B2.2** 默认入口、前排四箱，按食品、药品、工具、仪器顺序搬运。任务计时取首次执行行为树到第四次吸盘确认释放的仿真时间。保持场地运行到独立验收完成。只读脚本从 Gazebo 世界位姿检查过杆和底面四角，控制程序只使用传感器与反馈。四个箱子都要落稳且整个底面在本类区域内。

四箱启动后会自动驾驶，保持单一速度来源。结束后保留场地可运行 `./demo zones`，仅补查落点。历史三轮固定参数复测为 80.102、80.084、80.082 仿真秒，实际成绩取当场打印结果。另一次复测曾触发保护停车，随后将超时和两类反馈过期分别记录，后两轮成功。失败与成功均见实测数据。[轨迹回放](src/training_mission/delivery.gif) 由仿真数据绘制。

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
