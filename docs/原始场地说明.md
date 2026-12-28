# 移动机器人考核仿真

本工作区提供 Gazebo 场地、四轮差速机器人模型、四自由度机械臂和吸盘仿真。公共题从这里接入 ros2_control。

## 构建与启动

使用 Ubuntu 24.04。先安装 ROS 2 Jazzy、rosdep 和 colcon。首次使用 rosdep 时先运行 `sudo rosdep init`。在新终端进入 `training_ws`，执行以下命令安装 Gazebo Harmonic 依赖并启动仿真。

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH
unset ROS_PACKAGE_PATH PYTHONPATH LD_LIBRARY_PATH

source /opt/ros/jazzy/setup.bash &&
rosdep update &&
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y &&
source /opt/ros/jazzy/setup.bash &&
colcon build --symlink-install &&
source install/local_setup.bash &&
ros2 launch training_bringup sim.launch.py
```

安装后第二次加载 Jazzy 会将新装的 Gazebo 库加入搜索路径。若此前构建失败，可将构建命令改为 `colcon build --symlink-install --cmake-clean-cache`，让 CMake 重新查找依赖。

启动后，`training_robot` 出现在入口区，场地内有八个带标签的物资块、四色放置区和两根低挡杆。底盘和机械臂在接入控制前是被动关节。用 `gui:=false` 仅启动服务端。ROS 节点可设 `use_sim_time:=true` 跟随 `/clock`。

## 模型与控制接入

- `training_description` 的 `urdf/platform.xacro` 定义 `training_platform` 宏。可在自己的 Xacro 中引用它并添加控制接口，启动时用 `robot_xacro:=/绝对路径/你的模型.urdf.xacro` 传入。
- 四个轮关节为 `front_left_wheel_joint`、`rear_left_wheel_joint`、`front_right_wheel_joint`、`rear_right_wheel_joint`。四个臂关节为 `arm_1_joint` 至 `arm_4_joint`。轮半径、左右轮距和关节限位可从模型读取。底盘参考系为 `base_footprint`，吸盘口中心为 `suction_tip`。
- 公共题使用 ROS 2 官方 `teleop_twist_keyboard`，可安装 `ros-jazzy-teleop-twist-keyboard`。按你的控制器接口设置速度话题与消息类型。使用带时间戳的消息时，键盘节点也应使用仿真时间。

## 固定抓取工位

启动时添加 `spawn:=pickup`，机器人会在近排物资前启动，车头朝世界坐标系 +X，目标块中心在车头方向约 0.445 米处（以 `base_footprint` 为参考）。物资块边长为 0.20 米，静置后顶面离地约 0.20 米。计算抓取姿态时，令 `suction_tip` 的 +X 轴朝下，吸盘口对准物资块顶面内部，并保留约 1–13 毫米间隙。

| 接口 | 用途 |
| --- | --- |
| `/suction/set`，`std_srvs/srv/SetBool` | `true` 开启吸盘，`false` 关闭并释放物资。服务返回值表示开关请求已收到。 |
| `/suction/sealed`，`std_msgs/msg/Bool` | 仿真中的吸附状态。后启动的订阅端可使用 `transient_local` 获取最近一次状态。 |

吸附成功后，物资块应随吸盘一起抬起。重新启动仿真即可恢复固定工位。

## 视觉与导航

场地中有食品、工具、仪器和药品四类物资，每类两块。默认 `seed:=7` 固定远排标签顺序，`bar_gap:=1.0` 将挡杆间通道设为 1 米。完成默认场地的验收后，可更换种子或将通道宽度设在 0.85–1.05 米内，测试场景变化。

启动日志会打印场地文件所在目录，也可用 `run_directory:=/绝对路径/输出目录` 指定。该目录包含 `training_room.sdf` 和两份可加载的栅格地图。地图 `field.yaml` 包含围墙和挡杆，`localization.yaml` 包含围墙。导航题可从源码中的 `src/training_sim/config/field.yaml` 读取前排物资的位置、类别顺序和对应放置区。

用 `sensors:=true` 开启 RGB-D 相机和三维雷达。RGB、深度和相机内参分别发布在 `/training/camera/image`、`/training/camera/depth_image`、`/training/camera/camera_info`，点云发布在 `/training/lidar/points`。使用自定义机器人 Xacro 时，可将启动参数 `sensors` 转交给模型宏的 `with_sensors` 参数。

模型来源和许可见同目录的 `NOTICE` 与 `LICENSE`。
