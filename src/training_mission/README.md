# B2.2 四块物资自动搬运

在工作区构建后，先关闭旧仿真和速度发布程序，再执行下面两行。默认打开 Gazebo，加上 `gui:=false` 可无窗口运行。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_mission delivery.launch.py
```

从默认入口按食品、药品、工具、仪器的顺序取放，终端打印每次释放及总仿真用时。结束后场地保留，按 Ctrl+C 关闭。完整任务使用 [delivery.xml](config/delivery.xml) 和 C++ 行为树，按默认固定场地的路线行驶，用激光雷达匹配围墙，轮式里程计补偿测量间隔。速度由任务程序独占，不要同时发送其他导航目标或遥控指令。此路线针对默认场地，未提供动态障碍重规划。

[最终版第一次复测的轨迹回放](delivery.gif) · 80.102 仿真秒，四块归位，底盘 7 次、物资 4 次从两杆之间通过。回放由 Gazebo 位姿记录绘制，画面加速播放。

## 四箱搬运的代码优化过程

以第一次执行行为树为起点，以吸盘反馈确认第 4 次释放为终点。所有阶段都从默认入口启动，保留原场地、取放顺序、8 次停稳检查和吸盘反馈。表中为逐步累积改动后的单次实测，同一行的多项改动合并测试。

| 阶段 | 代码改动 | 仿真秒 |
|---|---|---:|
| 原版 | 底盘全程限速 0.40 m/s，逐段停车 | 163.016 |
| 分段限速 | 仅七段中线长直道提速，载货 0.55 m/s，空返 0.60 m/s | 145.436 |
| 加减速和并行 | 长直道调至 0.85 和 0.95 m/s，重设制动与转向参数，空载时并行抬臂或收臂 | 93.156 |
| 连续过弯 | 先让入口、回中线和外侧放置区等 9 处途经点带速衔接 | 84.402 |
| 内侧路线 | 工具和仪器进放置区也连续过弯，共 11 处，仪器斜取斜放 | 83.230 |
| 分段微调 | 载货中线调至 0.93 m/s，横移和进放置区各自限速 | 80.294 |
| 仪器取货 | 将转向前的横向路点从 y=-0.445 改到 -0.38 m，仪器底面最小边距由 23.7 增至 38.1 mm | 80.164 |

### 代码阅读顺序

1. [delivery.xml](config/delivery.xml) 决定各段的限速、转弯和停车。先看入口的 Parallel，再看 Carry 和 Return。取货、放货前必须停稳，外侧箱先短退，工具放下后回中线的距离短，仍停车换向。仪器从侧面吸取，提前转向斜放，减小箱体最终旋转角并避开已放好的工具。
2. [delivery.launch.py](launch/delivery.launch.py) 向 [control.launch.py](../training_control/launch/control.launch.py) 传入 [delivery_limits.yaml](config/delivery_limits.yaml)。底盘控制器在原配置上追加四箱限速，其他入口默认保留 0.40 m/s 和 1.20 rad/s。
3. [route.hpp](src/route.hpp) 在每次更新时读取雷达定位和里程计。停车点的目标末速为零，途经点先减到 `corner_speed` 再向 `exit_heading` 转弯。按 1.4 m/s² 预留制动距离，控制器线加减速度上限为 2.0 m/s²。初试倒车弯后横向偏差达到 0.208 m，触发 0.16 m 保护。根据轨迹将 0.46 m/s 空载倒车直角弯的起转位置提前 0.24 m，保留偏差保护。更改车模、速度或弯角后需要重新验证。
4. [actions.hpp](src/actions.hpp) 把零位到预备位的动作放到起步阶段。释放反馈确认后，收臂和倒车可以同时运行。两支均成功才继续，吸取和抬升仍先后执行。试跑中出现过机械臂服务可见但控制器尚未激活导致拒单，[delivery.cpp](src/delivery.cpp) 现在还会等到四关节反馈再开始任务。

### 固定参数后的复测

默认场地，Gazebo 无窗口模式，三次分别重新启动仿真。各列时间均为从行为树启动算起的累计仿真秒。最后一列取四箱落稳后的最小底面边距。

| 复测 | 食品 | 药品 | 工具 | 仪器及总用时 | 归位 | 底盘过杆 | 最小边距 |
|---|---:|---:|---:|---:|---:|---:|---:|
| 1 | 18.700 | 42.736 | 61.818 | 80.102 | 4/4 | 7/7 | 38.2 mm |
| 2 | 18.700 | 42.720 | 61.802 | 80.084 | 4/4 | 7/7 | 38.5 mm |
| 3 | 18.732 | 42.700 | 61.766 | 80.082 | 4/4 | 7/7 | 38.4 mm |

平均 80.089 仿真秒，较原版单次基准缩短 82.927 秒，约 50.87%。三轮均记录到四箱各自离地过杆。运行中取放停车期间可能看到控制器速度指令超时制动提示，任务会在收到停稳和取放反馈后继续。

### 复现和独立验收

从已有工作区重新构建修改过的两个包。全程验收时先在终端一启动下方脚本，再在终端二按本页开头命令启动仿真。脚本只订阅 Gazebo 位姿，检查穿过挡杆平面时的车体横向范围和箱底四角，再检查最终落点。计时以任务节点的释放反馈为准。

```bash
cd ~/workspace/training_ws
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
colcon build --symlink-install --packages-select training_control training_mission
source install/local_setup.bash
python3 src/training_mission/test/check_zones.py --watch
```

若只检查最终落点，可在任务结束、仿真仍运行时从另一个终端执行下方命令。该脚本依赖本机 Gazebo Harmonic Python 绑定，仅作事后评估，不参与控制或计时。

```bash
source ~/workspace/training_ws/install/setup.bash
python3 ~/workspace/training_ws/src/training_mission/test/check_zones.py
```

复用考核方的模型、场地、传感器与 ROS 2 Jazzy、ros2_control、BehaviorTree.CPP 4。OpenAI Codex 辅助实现行为节点、激光定位、路径跟踪和仿真验收。

---

# 单箱练习 · 从默认入口抓起工具箱

本节把 B2.1 的导航和 A4 的抓取连起来。车从入口出发，停到前排第二个箱子前，调整位置，吸住并抬起工具箱。程序随后退出，吸盘继续保持吸附，方便你观察。完整搬运请使用上方的 delivery.launch.py。

![第三次试跑的车载相机画面，按任务日志标注，已加速](pickup.gif)

图里用 RGB 画面展示车看到的东西。代码实际用深度图测距离，靠已知的货位顺序选择工具箱，没有读标签文字。

## 1. 直接看效果

工作区已经写好并编译过。先按 Ctrl+C 关闭之前的仿真，避免同时启动两个场地。终端一执行下面两行，打开 Gazebo 看车和箱子。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation navigation.launch.py gui:=true rviz:=false
```

终端二先查导航状态，等到 `active [3]`。刚启动时如果查不到或尚未激活，等几秒再查。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /bt_navigator
```

然后在终端二只执行一次下面这行。不要同时运行键盘遥控、A4 的 arm_control 或其他导航目标。任务树会自己发目标，直接从默认入口开始。

```bash
ros2 run training_mission pickup
```

第三次试跑的日志去掉了时间戳，便于和 XML 对照。

```text
请 Nav2 导航到工具箱前方的观察点
已连续收到 10 条静止的里程计反馈
箱心估计 x=0.820 y=-0.003 m，直行 0.375 m
已连续收到 10 条静止的里程计反馈
先到上方，再下降
吸盘服务成功，sealed=true
抬升工具箱
取货成功，保持吸附。取货用时 23.34 仿真秒
```

你可以在任务退出后再读一次插件保留的反馈。正常会看到 `data: true`。同时在 Gazebo 侧面观察箱底和地面间的空隙。

```bash
ros2 topic echo /suction/sealed std_msgs/msg/Bool --once --qos-durability transient_local --qos-reliability reliable --no-daemon
```

任务是单次运行，成功后 `ros2 node list` 里会少掉 `/pickup`。如果已有密封，重新运行会拒绝再次取货。要从头练习，关闭终端一的仿真并重新启动。

## 2. 先看两个 XML，分清谁在指挥谁

- [pickup.xml](config/pickup.xml) 由新程序 `pickup` 读取，管理取货的先后顺序。
- [navigate.xml](../training_navigation/config/navigate.xml) 由上一课的 `bt_navigator` 读取，管理一次导航里的规划、跟踪和失败重试。

任务树运行到 `DriveTo` 时，给 `/navigate_to_pose` 发一个目标。导航树完成后，任务树才进入第一个 `WaitStopped`。两个程序通过 Action 联络。

| 执行顺序 | 在哪看 | 什么时候往下走 |
| --- | --- | --- |
| 1. DriveTo | [actions.hpp](src/actions.hpp) | Nav2 返回成功，底盘已到观察点附近 |
| 2. WaitStopped | [robot.hpp](src/robot.hpp) | 收到 10 条连续静止的里程计反馈，准备观察 |
| 3. AlignBox | [align_box.hpp](src/align_box.hpp) | 车头对正，里程计显示短距离前进完成，已发零速度 |
| 4. WaitStopped | [robot.hpp](src/robot.hpp) | 重新收满 10 条静止反馈，准备动手臂 |
| 5. MoveArm | [actions.hpp](src/actions.hpp) | 两个轨迹点都执行成功，吸盘到箱顶附近 |
| 6. Grip | [actions.hpp](src/actions.hpp) | 服务确认开关成功，并且密封话题为 true |
| 7. MoveArm | [actions.hpp](src/actions.hpp) | 抬升轨迹成功，仍保持密封 |

## 3. 今天先读懂 WaitStopped

打开 [robot.hpp](src/robot.hpp)，先看最下面的 `class WaitStopped`。把它当作一个会被反复询问的小程序。

1. 第一次执行时，`onStart()` 记下时间，并把 `still_count` 清零。车在导航前可能静止了很久，这些旧数据不能算进来。
2. 回到文件上面的 `odom_sub`。每收到一条里程计消息，检查前进速度和转动速度。两项都足够小就加一，任意一项超限就清零。主循环多跑几次不会凭空增加计数。
3. 看 [pickup.cpp](src/pickup.cpp) 的 `executor.spin_some()` 和 `tree.tickExactlyOnce()`。前一句处理新消息，后一句推进任务树。当前节点上次返回 RUNNING，这次就进入它的 `onRunning()`。
4. 比如只收到第 7 条静止消息，就返回 RUNNING。第 10 条到了且里程计仍新鲜，就返回 SUCCESS，Sequence 进入下一步。超过 4 个仿真秒仍未确认停车，返回 FAILURE，后面的伸臂动作不会执行。
5. `onHalted()` 负责处理中断。等待节点没有向机器人下命令，所以函数体为空。对位节点会发零速度，已接单的 Action 会尝试取消。

再回到 `factory.registerNodeType<WaitStopped>("WaitStopped", robot)`。尖括号内是 C++ 类名，引号内是 XML 标签名，最后传给它同一个 Robot。树中七个步骤只用了五种类，两个 WaitStopped 和两个 MoveArm 分别复用相同的实现。它们都在一个 ROS 节点中执行。

## 4. 这些数字和判断从哪里来

| 数字 | 来源和含义 |
| --- | --- |
| (1.30, 0.50) m | [场地配置](../training_sim/config/field.yaml) 的第一排、第二列，对应 tool |
| (0.48, 0.46) m | 本课试跑选择的底盘观察点，坐标系是 map。保留观察空间，避免 Nav2 直接冲向箱子 |
| 0.445 m | [sim.launch.py](../training_bringup/launch/sim.launch.py) 中固定取货工位的距离。现在从入口开过去，沿用 A4 的抓取距离 |
| 0.820 m、0.375 m | 第三次试跑时，相机估出箱心在车前 0.820 m，程序自动扣掉 0.445 m 后直行 0.375 m。每次都会重新测量 |
| 0.245 m、0.53 m、0.75 rad | [底盘模型](../training_description/urdf/platform.xacro) 和 [相机安装位置](../training_description/urdf/sensors.xacro) 给出前移、高度和俯角。焦距和图像中心读 CameraInfo |
| 两组关节角 | 沿用 [A4 的 arm_control.cpp](../training_control/src/arm_control.cpp)。下降用上方和接近两个点，抬升只用上方一个点 |
| 横向允许范围 | [吸盘插件](../training_sim/src/suction_system.cpp) 要求吸盘口中心在箱体局部 X、Y 两轴各偏离不超过 7.1 cm。还要满足高度间隙和角度条件 |

`AlignBox` 先从深度图选出车前高 5 至 17 cm 的可见箱面，用左右边界估计横向中心。箱子偏左就向左转，偏右就向右转。偏差小于等于 1.5 cm 且车停稳后，把当前里程计位置记作起点。车越靠近箱子，能看到的箱面越少，接下来用轮子反馈判断走了多远。

此方法假设观察范围内只有一个可见目标，适用于默认场地的这一段短距离直行。它没有类别识别，也没有在对位阶段运行 Nav2 避障。停车阈值、观察窗口、速度和超时时间是仿真调试值。相机安装或场地变化时需要重新验证。

## 5. 想自己从上一课复刻

[逐文件复制指南](PICKUP_GUIDE.md) 给出文件位置、完整内容和编译命令。已有工程直接运行即可。

三次独立启动默认场地的取货用时为 22.61、22.78 和 23.34 仿真秒。仿真位姿仅用于事后检查，工具箱中心从约 10 cm 升至约 17.2 cm。完整任务的计时截止于最后一块的释放反馈。

## 使用的资源

复用发放的场地和机器人、A4 关节轨迹与吸盘插件、B2.1 的 Nav2 导航入口。自定义行为使用 BehaviorTree.CPP 4 的 StatefulActionNode 和 ROS 2 Jazzy 的 rclcpp、rclcpp_action。OpenAI Codex 辅助编写任务节点、注释、复制指南与仿真验证。动图来自本项目 Gazebo 仿真中的车载相机。
