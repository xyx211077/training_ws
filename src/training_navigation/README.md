# B2 自主导航

演示完整到点导航请直接看 [第八步](NAVIGATION_GUIDE.md)。下方按搭建顺序保留各阶段，分步入口用于检查各自模块，每次只开一个。

## 第一步，准备定位用的二维扫描

本包复用 A 部分的控制器与传感器。仿真从默认入口启动，底盘保持静止。
单独运行 scan.launch.py 时只验证传感器、里程计与坐标变换。第四步会统一启动 AMCL。

### 构建和启动

在已有 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 和 A 部分依赖的环境中执行。
若缺少转换节点，安装 `ros-jazzy-pointcloud-to-laserscan`。请先关闭上一次的场地仿真。

```bash
cd ~/workspace/training_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to training_navigation
source install/local_setup.bash
ros2 launch training_navigation scan.launch.py run_directory:="$HOME/.ros/training_b2"
```

可追加 `gui:=false`。上述目录会在每次启动时重新生成场地和地图。
`localization.yaml` 对应不含低挡杆的定位地图，`field.yaml` 包含挡杆。
这两份地图是场地生成器的输出，后续将分别用于定位和规划。

### 在另一个终端检查数据

```bash
cd ~/workspace/training_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
ros2 control list_controllers
ros2 topic echo /training/lidar/points --once --field header
ros2 topic echo /scan --once --field header
ros2 topic echo /diff_drive_controller/odom --once --field child_frame_id
ros2 run tf2_ros tf2_echo odom lidar_link
```

两个传感器消息的 frame_id 应为 `lidar_link`，里程计子坐标系为 `base_footprint`。
最后一条命令会持续输出，按 Ctrl+C 退出。也可在 RViz2 中把 Fixed Frame 设为
`odom`，添加 LaserScan 显示，选择 `/scan` 和 Best Effort。
转换节点按需处理数据，查看点云订阅数时要保持一个 `/scan` 订阅者运行。

### 阅读顺序

1. [scan.launch.py](launch/scan.launch.py) 通过 IncludeLaunchDescription 启动 A 部分，
   设置 `sensors:=true`。转换节点订阅的 `cloud_in` 重映射到 `/training/lidar/points`。
2. [scan.yaml](config/scan.yaml) 中的高度相对雷达原点。通过模型的两段固定变换可知，
   雷达离地约 0.40 m，因此当前选取离地约 0.24 至 0.59 m 的点，按角度投影成 360 个距离。
3. 查看 `/scan` 的 ranges。近处车体回波和地面已按参数过滤，个别方向没有有效点时为 inf。
   入口处实测样例如下。图中只使用雷达数据，没有使用世界真值。

![入口扫描样例](scan_example.png)

此扫描只用于定位。它会漏掉低挡杆、物资块和 0.34 m 内的近距离障碍。
后续避障需要另接原始点云和含挡杆地图，同时考虑抓取后车体前方占用的空间。

## 第二步，在 RViz2 中对照机器人和雷达的坐标系

构建并加载工作空间后，根据当前是否已经启动仿真，选择下面一种方式。

**还没启动仿真**时，一条命令可以同时启动 Gazebo、控制器、点云转换和 RViz2。
`gui:=false` 只关闭 Gazebo 的图形窗口。想同时看两个窗口可以改成 `gui:=true`。

```bash
ros2 launch training_navigation scan.launch.py gui:=false rviz:=true run_directory:="$HOME/.ros/training_b2"
```

**已有 scan.launch.py 在运行**时，在加载了工作空间的新终端只打开 RViz2。

```bash
rviz2 -d "$(ros2 pkg prefix --share training_navigation)/rviz/scan.rviz" --ros-args -p use_sim_time:=true
```

![入口处的机器人、坐标轴和黄色雷达回波](rviz/scan_view.png)

在左侧展开 `TF → Tree → odom`，沿着子节点一直点到 `lidar_link`。
当前视图只显示下面这条分支。取消勾选 RobotModel 可以看到被车身挡住的坐标轴。

| 父坐标系 → 子坐标系 | 描述 | 在哪里定义 |
| --- | --- | --- |
| odom → base_footprint | 底盘相对里程计起点的位姿，随车轮运动更新 | training_control/config/controllers.yaml |
| base_footprint → base_link | 车身原点在底盘地面参考点上方 0.17 m | training_description/urdf/platform.xacro |
| base_link → lidar_link | 雷达在车身原点后方 0.06 m、上方 0.23 m | training_description/urdf/sensors.xacro |

另开终端并加载 ROS 环境，查询雷达相对底盘地面参考点的位置。

```bash
ros2 run tf2_ros tf2_echo base_footprint lidar_link
```

等几秒收到 TF 后，应看到 `Translation: [-0.060, 0.000, 0.400]`，按 Ctrl+C 结束。
固定关节由 robot_state_publisher 发布到 /tf_static，移动底盘不会改变这组数。
将命令中的两个坐标系换成 `odom base_footprint`，就能看到差速控制器通过 /tf 发布的底盘位姿。

在 [scan.rviz](rviz/scan.rviz) 里找 `Fixed Frame: odom` 和 `Value: /scan`。
雷达以 lidar_link 为参考报告距离，RViz2 根据 TF 把回波放到 odom 中。
黄色点表示当前扫描。此时还没有加载地图，也没有定位节点提供 map 到 odom 的变换。

## 第三步，加载比赛地图

仿真启动时，场地生成器会在 `run_directory` 中生成两张地图。
`localization.yaml` 对应定位地图，`field.yaml` 包含低矮挡杆等场地物体。
本步骤先使用定位地图。

先按第一步启动仿真，再打开一个终端运行地图服务。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation map.launch.py
```

在另一个终端检查地图服务和消息。用 transient_local 接收节点之前发布的地图。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /map_server
ros2 topic echo /map nav_msgs/msg/OccupancyGrid --once --qos-durability transient_local --qos-reliability reliable --field info
```

正常结果中，生命周期状态为 `active`，地图信息约为 `width: 360`、
`height: 220`、`resolution: 0.02`。地图原点是 `(-1.0, -2.2)`，表示栅格图的
左下角在世界坐标中的位置。YAML 中的 `image: localization.pgm` 是相对于
YAML 文件所在目录的图片路径，因此两份文件必须放在同一个目录。

要在第三步单独查看含挡杆的地图，先关闭已启动的地图服务，再运行下列命令。

```bash
ros2 launch training_navigation map.launch.py map:="$HOME/.ros/training_b2/field.yaml"
```

当前地图只由 `map_server` 发布。它还没有根据 `/scan` 判断机器人位置，
因此现在不会产生 `map -> odom`。下一步加入 AMCL 后，地图才会和里程计坐标系连接起来。

只检查地图外形时，可以另开终端运行：

```bash
rviz2 -d "$(ros2 pkg prefix --share training_navigation)/rviz/map.rviz"
```

RViz2 的 Fixed Frame 应为 `map`，Map 显示订阅 `/map`。此时看不到机器人是正常的，
因为机器人当前位于 `odom` 坐标系，`map -> odom` 还没有由 AMCL 发布。

## 第四步，使用 AMCL 在地图中定位

本步依赖 nav2_amcl、nav2_map_server、nav2_lifecycle_manager 和 RViz2。
先关闭之前单独启动的 scan.launch.py 和 map.launch.py，防止同一话题有多个发布者。
编译后可在任意目录运行下面两行。场地生成器会重新生成 ~/.ros/training_b2 中的仿真文件和地图。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation localization.launch.py
```

默认 Gazebo 在后台运行，只打开 RViz2。追加 `gui:=true` 可同时显示 Gazebo，
追加 `rviz:=false` 可关闭 RViz2。可用 `run_directory` 指定另一输出目录。
车身应在地图左侧入口，车头朝右，橙红色点应大致沿着入口和上下墙面分布。

![定位视图实测](rviz/localization_view.png)

### 按数据流读代码

1. [localization.launch.py](launch/localization.launch.py) 复用 scan.launch.py 生成场地和扫描，
   map.launch.py 读取同一目录的 localization.yaml。两个管理器分别激活 map_server 和 amcl。
2. [amcl.yaml](config/amcl.yaml) 的入口坐标来自 training_sim/config/field.yaml 的 start_center。
   初值适用于从入口朝 +X 启动。重新放车后，可用 RViz2 的 2D Pose Estimate
   在车所在位置按下鼠标，沿车头方向拖动后松开。
3. AMCL 从 TF 读取 odom 到 base_footprint 的运动，预测机器人可能在哪些位置、朝向哪里。
   它用 /scan 与 /map 的匹配程度给这些候选位姿打分，发布 /amcl_pose 和 map 到 odom 的变换。
   本步骤不读取 Gazebo 实时真值，不启动路径规划，也不自动驾驶。
4. [localization.rviz](rviz/localization.rviz) 以 map 为固定坐标系，借助整条 TF 链显示机器人。

### 在另一个终端验证

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /amcl
ros2 topic echo /amcl_pose geometry_msgs/msg/PoseWithCovarianceStamped --once --qos-reliability reliable --qos-durability transient_local --field pose.pose
ros2 run tf2_ros tf2_echo map base_footprint
```

等待仿真加载完成。生命周期应为 `active [3]`，入口平移量约为 `[-0.400, 0.000, 0.000]`。
最后一条命令持续显示底盘相对于地图的位置，按 Ctrl+C 结束查询。
若开始时提示找不到 map，先等几秒让 TF 到达。持续无输出时检查 /scan 和 /map，
以及 `ros2 run tf2_ros tf2_echo odom base_footprint` 是否有数据。

车静止时 /amcl_pose 可能保持上次的估计。车移动时，两次 AMCL 更新之间，
TF 仍使用最新的轮式里程计，所以这两种读数可能相差几厘米。
入口初值与一次短距离直行只用于检查定位流程，整场导航和避障还需要单独验证。

## 第五步，查看全局和局部代价地图

本步新增 C++ 入口，首次使用或修改 C++ 后按第一步重新编译。关闭之前的场地仿真，
在任意目录运行下面两行。默认只打开 RViz2，追加 `gui:=true` 可同时看 Gazebo。
和第四步一样，场地文件默认写入 ~/.ros/training_b2。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation costmap.launch.py
```

等待 AMCL 建立 map → odom 后，左侧入口处会出现机器人。刚开始的等待 TF 提示应当停止。

![默认入口处实测的全局代价地图](rviz/costmap_view.png)

### 对照画面读代码

1. [costmap.launch.py](launch/costmap.launch.py) 复用定位流程。AMCL 继续订阅 /map，
   第二个地图服务器将本次仿真生成的 field.yaml 发布到 /planning_map，保留固定挡杆。
2. 在 [costmap.rviz](rviz/costmap.rviz) 左侧取消 Global Costmap，仅保留 Planning Map
   作为底图。两根挡杆在底图上，物资块不在。勾选 Lidar Obstacles 并放大入口前方，
   观察 /global_costmap/obstacle_layer 标出的离散点。每次切换时先关掉上一个彩色图层。
3. [costmaps.yaml](config/costmaps.yaml) 的 plugins 按顺序叠加静态地图、点云障碍和膨胀代价。
   雷达原始点云与定位用的 /scan 分两路处理。点云转换至 map 或 odom 后，障碍层只标记
   离地约 0.05 至 0.65 m 的回波。地面附近的点可参与清除旧标记。高度和量程是调试初值。
4. 打开 Global Costmap 看整场，再换成 Local Costmap 看随车移动的窗口。
   膨胀半径 0.40 m 控制代价影响范围。彩色区域还包含不同代价等级，不能把整片都视为障碍实体。
   Footprint 是默认空载姿态的近似外轮廓，尺寸依据 platform.xacro 的车身、车轮和机械臂。

### 在另一个终端检查

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /global_costmap/global_costmap
ros2 lifecycle get /local_costmap/local_costmap
ros2 topic echo /global_costmap/costmap --once --field info
ros2 topic echo /local_costmap/costmap --once --field info
```

两个节点都应为 `active [3]`。全局图在 map 中，360 × 220 格。局部图在 odom 中，
200 × 200 格。两者每格 0.02 m。本机入口测试中，原始点云在 8 个物资块附近都留下了标记，
远处的挡杆依靠静态层补全。雷达仍有遮挡和近距离盲区，未标记区域不能保证无障碍。
当前只验证了地图更新和短距离直行。规划路线、自动通过通道、携带物资时更新轮廓留给后续步骤。

[costmap_node.cpp](src/costmap_node.cpp) 是独立演示用的入口。本机 Jazzy 独立程序曾在退出时
销毁回调组发生段错误。这里使用 pluginlib 持有图层库引用，等节点销毁后再释放。
本步骤的代价地图管理器只负责生命周期切换，关闭了 bond 心跳监测。
后续接入 Nav2 规划器和控制器时应由它们管理代价地图，避免重复启动同名节点。

## 第六步，用 A* 规划全局路径

[按文件分段复制和学习 C++ 回调](PLANNER_GUIDE.md)。首次使用按第一步编译。
需要 nav2_planner、nav2_navfn_planner 和 nav2_msgs。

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

本机使用终端发布示例目标，收到 588 个点，折线约 5.88 m。x 接近 3.60 m 时，y 约为 0.04 m，
位于两根挡杆之间。点数会随定位与观测变化。这里只验证规划，尚未验证车身转弯的实际间隙或带货通行。

## 第七步，空载路径跟踪

[打开带完整复制步骤的教程](FOLLOW_GUIDE.md)。首次使用按第一步编译，需安装 nav2_controller 和 nav2_regulated_pure_pursuit_controller。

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

本步单次规划，局部图参与控制器的碰撞检查。尚未加入堵路重规划、恢复行为和带货轮廓。
演示目标 (4.85, 1.35) 用于空载通行测试，取放货物时还需要单独选择底盘停靠点。

## 第八步，行为树导航和有限重试

[逐段复制步骤、实测曲线和临时封路练习](NAVIGATION_GUIDE.md)。首次使用按第一步编译。
需要 nav2_bt_navigator、nav2_behavior_tree、nav2_behaviors。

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

规划或跟踪失败时，先取消当前跟踪，重置代价地图并等待 2 秒，再尝试规划。最多重试 3 次。
当前仅验证默认场地的空载导航，未覆盖携带物资、所有遮挡或动态障碍场景。

### 来源

复用发放的 training_ws 场地与模型、A 部分 training_control 和 ROS 2 官方
[pointcloud_to_laserscan](https://github.com/ros-perception/pointcloud_to_laserscan)。
可视化使用 ROS 2 Jazzy 的 RViz2 和 tf2_ros。定位复用 Nav2 Jazzy 的
[AMCL](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_amcl) 和地图服务器。
代价地图使用 [Nav2 Jazzy 的 Costmap2DROS 和图层插件](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_costmap_2d)。
全局规划使用 [Nav2 Planner Server](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_planner) 和 [NavFn](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_navfn_planner)。
路径跟踪使用 [Nav2 Controller Server](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_controller) 和 [Regulated Pure Pursuit](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_regulated_pure_pursuit_controller)。
第八步参考 [Nav2 Jazzy 默认导航树](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml)，使用内置行为树节点和等待动作。
OpenAI Codex 辅助完成启动文件、C++ 入口、参数与视图配置、仿真验证和示例图片。
