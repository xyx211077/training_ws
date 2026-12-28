# B2.2 第一步 · 逐文件复刻取货程序

当前工作区已经有这七个文件。只想读代码时，先打开 [运行与讲解](README.md)。想跟着敲一遍时，在上一课的工作区副本中新建 training_mission。不要把同名包复制两份放进同一个 src。

下面的命令按默认工作区路径写。每个标题给出相对于 training_mission 的文件名。先创建目录，在编辑器里按顺序新建文件，再把对应代码块整段放进去。C++ 和 XML 内容只放在文件里。

```bash
cd ~/workspace/training_ws/src
mkdir -p training_mission/config training_mission/src
```

## 1. [config/pickup.xml](config/pickup.xml)

先写七步顺序。Sequence 遇到 RUNNING 会等待当前动作，遇到 FAILURE 会结束本次任务。

```xml
<root BTCPP_format="4" main_tree_to_execute="PickTool">
  <BehaviorTree ID="PickTool">
    <Sequence>
      <!-- 先让 Nav2 开到观察点。这里写底盘的地图坐标，单位是米。 -->
      <DriveTo x="0.48" y="0.46"/>
      <WaitStopped/>
      <!-- 从这里开始看车前的箱子，吸盘下降时在车身原点前方约 0.445 m。 -->
      <AlignBox reach="0.445"/>
      <WaitStopped/>
      <!-- 把 A4 拆成三步。没有确认吸住就不会执行 lift。 -->
      <MoveArm phase="approach"/>
      <Grip/>
      <MoveArm phase="lift"/>
    </Sequence>
  </BehaviorTree>
</root>

<!-- 模块作用总结
  从默认入口接近前排工具箱，停车、对位、再次停车、下降、吸取和抬升。
  本节停在保持吸附的状态，方便检查箱子是否离地。
-->
```

## 2. [src/robot.hpp](src/robot.hpp)

先找最下面的 WaitStopped，再向上看里程计回调。Step 是所有动作的共同父类，Robot 保存 ROS 接口和反馈。

```cpp
#pragma once

#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "behaviortree_cpp/action_node.h"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"

using Status = BT::NodeStatus;
using Navigate = nav2_msgs::action::NavigateToPose;
using Trajectory = control_msgs::action::FollowJointTrajectory;
using Switch = std_srvs::srv::SetBool;
using Odom = nav_msgs::msg::Odometry;
using Speed = geometry_msgs::msg::TwistStamped;

// 一棵树共用一个 ROS 节点。行为树里的每个动作都能读取同一份反馈。
class Robot : public rclcpp::Node
{
public:
    Robot() : Node("pickup", rclcpp::NodeOptions().append_parameter_override("use_sim_time", true))
    {
        nav = rclcpp_action::create_client<Navigate>(this, "/navigate_to_pose");
        arm = rclcpp_action::create_client<Trajectory>(this, "/arm_controller/follow_joint_trajectory");
        suction = create_client<Switch>("/suction/set");
        velocity = create_publisher<Speed>("/diff_drive_controller/cmd_vel", 1);
        seal_sub = create_subscription<std_msgs::msg::Bool>(
            "/suction/sealed", rclcpp::QoS(1).transient_local(),
            [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
                sealed = msg->data;
                have_seal = true;
            });
        odom_sub = create_subscription<Odom>(
            "/diff_drive_controller/odom", rclcpp::SensorDataQoS(),
            [this](Odom::ConstSharedPtr msg) {
                odom = msg;
                const auto &v = msg->twist.twist;
                // 只累计连续静止的新消息。反复读取同一条里程计不会增加次数。
                if (std::abs(v.linear.x) < 0.01 && std::abs(v.angular.z) < 0.03)
                    ++still_count;
                else
                    still_count = 0;
            });
    }

    bool fresh_odom()
    {
        return odom && std::abs((now() - rclcpp::Time(odom->header.stamp)).seconds()) < 0.3;
    }

    void drive(double forward, double turn)
    {
        Speed cmd;
        cmd.header.stamp = now();
        cmd.twist.linear.x = forward;
        cmd.twist.angular.z = turn;
        velocity->publish(cmd);
    }

    void set_suction(bool enabled)
    {
        auto request = std::make_shared<Switch::Request>();
        request->data = enabled;
        reply = suction->async_send_request(request).share();
    }

    rclcpp_action::Client<Navigate>::SharedPtr nav;
    rclcpp_action::Client<Trajectory>::SharedPtr arm;
    rclcpp::Client<Switch>::SharedPtr suction;
    rclcpp::Client<Switch>::SharedFuture reply;
    rclcpp::Publisher<Speed>::SharedPtr velocity;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr seal_sub;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub;
    Odom::ConstSharedPtr odom;
    int still_count = 0;
    bool have_seal = false;
    bool sealed = false;
};

// 各个动作都需要机器人、计时和失败日志，写在父类里。
class Step : public BT::StatefulActionNode
{
public:
    Step(const std::string &name, const BT::NodeConfig &config, std::shared_ptr<Robot> robot)
        : BT::StatefulActionNode(name, config), robot_(robot) {}

    static BT::PortsList providedPorts() { return {}; }

protected:
    std::shared_ptr<Robot> robot_;
    rclcpp::Time start_;
    double elapsed() const { return (robot_->now() - start_).seconds(); }

    Status fail(const char *message)
    {
        RCLCPP_ERROR(robot_->get_logger(), "[%s] %s", name().c_str(), message);
        return Status::FAILURE;
    }
};

class WaitStopped : public Step
{
public:
    using Step::Step;

    Status onStart() override
    {
        start_ = robot_->now();
        robot_->still_count = 0;
        return Status::RUNNING;
    }

    Status onRunning() override
    {
        if (elapsed() > 4.0)
            return fail("未能确认底盘停稳");
        if (!robot_->fresh_odom() || robot_->still_count < 10)
            return Status::RUNNING;
        RCLCPP_INFO(robot_->get_logger(), "已连续收到 10 条静止的里程计反馈");
        return Status::SUCCESS;
    }

    void onHalted() override {}
};

/*
模块作用总结
Robot 负责和 ROS 2 通信，Step 保存每个行为的公共数据。
WaitStopped 等待底盘连续停稳，是阅读自定义行为节点的第一站。
*/
```

## 3. [src/actions.hpp](src/actions.hpp)

先看 DriveTo 的 onStart 如何把 XML 的两个数字填入地图目标。再看 MoveArm 和 Grip。最后看顶部的 SendGoal，导航和机械臂共用这段等待结果的逻辑。

```cpp
#pragma once

#include <future>
#include "robot.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

// 导航和机械臂都是 ROS 2 Action。把相同的收发过程写一次。
// Action 在 DriveTo 里代表 Navigate，在 MoveArm 里代表 Trajectory。
template<class Action>
class SendGoal : public Step
{
    using Client = rclcpp_action::Client<Action>;
    using Handle = rclcpp_action::ClientGoalHandle<Action>;
    typename Client::SharedPtr client_;
    std::shared_future<typename Handle::SharedPtr> accepted_;
    typename Handle::SharedPtr handle_;
    std::shared_future<typename Handle::WrappedResult> result_;
    double timeout_ = 0;

public:
    using Step::Step;

    Status send(typename Client::SharedPtr client, const typename Action::Goal &goal, double timeout)
    {
        start_ = robot_->now();
        timeout_ = timeout;
        client_ = client;
        handle_.reset();
        accepted_ = client_->async_send_goal(goal);
        return Status::RUNNING;
    }

    Status onRunning() override
    {
        using namespace std::chrono_literals;
        if (elapsed() > timeout_)
        {
            onHalted();
            return fail("等待 Action 超时");
        }
        if (!handle_)
        {
            // wait_for(0s) 只问回复到了没有，让主循环继续处理其他 ROS 消息。
            if (accepted_.wait_for(0s) != std::future_status::ready)
                return Status::RUNNING;
            handle_ = accepted_.get();
            if (!handle_)
                return fail("服务器拒绝了目标");
            result_ = client_->async_get_result(handle_);
        }
        if (result_.wait_for(0s) != std::future_status::ready)
            return Status::RUNNING;

        const auto &reply = result_.get();
        handle_.reset();
        if (reply.code != rclcpp_action::ResultCode::SUCCEEDED ||
            !reply.result || reply.result->error_code != 0)
            return fail("Action 未成功，停止后续步骤");
        return Status::SUCCESS;
    }

    void onHalted() override
    {
        // 若刚收到接单回执，也尝试取消这一单，避免影响其他客户端。
        if (!handle_ && accepted_.valid() &&
            accepted_.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
            handle_ = accepted_.get();
        if (handle_ && rclcpp::ok())
            client_->async_cancel_goal(handle_);
    }
};

class DriveTo : public SendGoal<Navigate>
{
public:
    using SendGoal::SendGoal;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<double>("x"), BT::InputPort<double>("y")};
    }

    Status onStart() override
    {
        Navigate::Goal goal;
        goal.pose.header.frame_id = "map";
        goal.pose.header.stamp = robot_->now();
        goal.pose.pose.position.x = getInput<double>("x").value();
        goal.pose.pose.position.y = getInput<double>("y").value();
        goal.pose.pose.orientation.w = 1.0;  // 面向地图 +X
        RCLCPP_INFO(robot_->get_logger(), "请 Nav2 导航到工具箱前方的观察点");
        return send(robot_->nav, goal, 60.0);
    }
};

class MoveArm : public SendGoal<Trajectory>
{
    bool lifting_ = false;

public:
    using SendGoal::SendGoal;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("phase")};
    }

    Status onStart() override
    {
        const auto phase = getInput<std::string>("phase").value();
        if (phase != "approach" && phase != "lift")
            return fail("未知机械臂动作");
        lifting_ = phase == "lift";
        // 下降前应该空载，抬升前应该已经吸住。
        if (!robot_->fresh_odom() || robot_->still_count < 10 || robot_->sealed != lifting_)
            return fail("底盘未停稳或吸盘状态与本阶段不符");

        // 复用 A4 的四个关节和两组姿态。每条新轨迹都从 0 秒重新计时。
        Trajectory::Goal goal;
        goal.trajectory.joint_names = {"arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint above;
        above.positions = {0.0, 0.625, -0.550, 1.496};
        above.velocities = {0.0, 0.0, 0.0, 0.0};
        above.time_from_start.sec = lifting_ ? 2 : 3;
        goal.trajectory.points.push_back(above);
        if (!lifting_)
        {
            auto down = above;
            down.positions = {0.0, 0.826, -0.306, 1.051};
            down.time_from_start.sec = 5;
            goal.trajectory.points.push_back(down);
        }
        RCLCPP_INFO(robot_->get_logger(), "%s", lifting_ ? "抬升工具箱" : "先到上方，再下降");
        return send(robot_->arm, goal, 10.0);
    }

    Status onRunning() override
    {
        if (lifting_ && !robot_->sealed)
        {
            onHalted();
            return fail("抬升期间丢失密封");
        }
        return SendGoal::onRunning();
    }
};

class Grip : public Step
{
public:
    using Step::Step;

    Status onStart() override
    {
        if (robot_->sealed)
            return fail("开启吸盘前已有密封");
        start_ = robot_->now();
        robot_->set_suction(true);
        return Status::RUNNING;
    }

    Status onRunning() override
    {
        using namespace std::chrono_literals;
        if (elapsed() > 5.0)
        {
            onHalted();
            return fail("5 秒内未确认吸附，已请求关闭吸盘，不抬升");
        }

        // 服务回复和密封话题可能先后到达，两者都满足才让 Sequence 继续。
        if (robot_->reply.wait_for(0s) != std::future_status::ready)
            return Status::RUNNING;
        if (!robot_->reply.get()->success)
        {
            onHalted();
            return fail("开启吸盘的请求失败");
        }
        if (!robot_->sealed)
            return Status::RUNNING;
        RCLCPP_INFO(robot_->get_logger(), "吸盘服务成功，sealed=true");
        return Status::SUCCESS;
    }

    void onHalted() override
    {
        if (rclcpp::ok())
            robot_->set_suction(false);
    }
};

/*
模块作用总结
DriveTo 发导航目标，MoveArm 发关节轨迹。两者共用 SendGoal 检查接单和最终结果。
Grip 通过服务开吸盘，再确认密封反馈。三个行为的执行顺序由 pickup.xml 决定。
*/
```

## 4. [src/align_box.hpp](src/align_box.hpp)

先看 onRunning 的两个阶段。distance_ 等于零时观察，得到正的距离后开始直行。最后的 locate_box 负责把深度图换成车身坐标，可以直接复用。

```cpp
#pragma once

#include <algorithm>
#include <cstring>
#include "robot.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"

// 本节限定在默认场地、空载初始臂姿、车前只有一个箱子的观察点使用。
class AlignBox : public Step
{
    using Image = sensor_msgs::msg::Image;
    using Info = sensor_msgs::msg::CameraInfo;
    rclcpp::Subscription<Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<Info>::SharedPtr info_sub_;
    Image::ConstSharedPtr image_;
    Info::ConstSharedPtr info_;
    geometry_msgs::msg::Point origin_;
    double reach_ = 0.0;
    double distance_ = 0.0;
    double last_frame_ = 0.0;

public:
    using Step::Step;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<double>("reach")};
    }

    Status onStart() override
    {
        reach_ = getInput<double>("reach").value();
        start_ = robot_->now();
        distance_ = 0.0;
        last_frame_ = 0.0;
        image_.reset();
        info_.reset();
        // 只在对位时接收大图。回调保存最新消息，由 onRunning 做判断。
        info_sub_ = robot_->create_subscription<Info>(
            "/training/camera/camera_info", rclcpp::SensorDataQoS(),
            [this](Info::ConstSharedPtr msg) { info_ = msg; });
        depth_sub_ = robot_->create_subscription<Image>(
            "/training/camera/depth_image", rclcpp::SensorDataQoS(),
            [this](Image::ConstSharedPtr msg) { image_ = msg; });
        return Status::RUNNING;
    }

    Status onRunning() override
    {
        if (!robot_->fresh_odom() || elapsed() > 12.0)
            return stop("里程计中断或对位超时");

        // distance_ 大于零表示已经对正，接下来只看轮子实际走了多远。
        const auto &p = robot_->odom->pose.pose.position;
        if (distance_ > 0.0)
        {
            const double remaining = distance_ - std::hypot(p.x - origin_.x, p.y - origin_.y);
            if (remaining <= 0.005)
                return stop();
            robot_->drive(std::clamp(remaining * 1.8, 0.035, 0.13), 0.0);
            return Status::RUNNING;
        }

        if (!image_ || !info_ ||
            std::abs((robot_->now() - rclcpp::Time(image_->header.stamp)).seconds()) > 0.3)
        {
            if (elapsed() - last_frame_ > 0.3)
                robot_->drive(0, 0);
            return Status::RUNNING;
        }
        last_frame_ = elapsed();
        double x, y;
        const bool found = locate_box(x, y);
        image_.reset();  // 每张图只处理一次
        if (!found)
            return stop("未看清前方单个箱子，检查深度图和观察点");

        // y 正表示箱子在左边。先小幅转向，看到箱子在正前方再停车测距离。
        if (std::abs(y) > 0.015)
        {
            robot_->still_count = 0;
            robot_->drive(0.0, std::clamp(2.0 * y, -0.25, 0.25));
            return Status::RUNNING;
        }
        robot_->drive(0, 0);
        if (robot_->still_count < 10)
            return Status::RUNNING;

        origin_ = p;
        distance_ = x - reach_;
        if (distance_ < 0.05 || distance_ > 0.60)
            return stop("所需前进距离超出本节对位范围");
        RCLCPP_INFO(robot_->get_logger(), "箱心估计 x=%.3f y=%.3f m，直行 %.3f m", x, y, distance_);
        depth_sub_.reset();
        info_sub_.reset();
        return Status::RUNNING;
    }

    void onHalted() override { stop(); }

private:
    Status stop(const char *reason = nullptr)
    {
        robot_->drive(0, 0);
        depth_sub_.reset();
        info_sub_.reset();
        return reason ? fail(reason) : Status::SUCCESS;
    }

    // 把相机里的像素换成车身坐标。第一次读只需知道返回 x 向前、y 向左。
    bool locate_box(double &x, double &y) const
    {
        const auto &im = *image_;
        const auto &k = info_->k;  // 焦距和图像中心由 CameraInfo 提供
        if (im.encoding != "32FC1" || im.is_bigendian || k[0] <= 0 || k[4] <= 0 ||
            im.width != info_->width || im.height != info_->height ||
            im.step < im.width * sizeof(float) || im.data.size() < im.step * im.height)
            return false;

        // platform.xacro 和 sensors.xacro 给出相机前移 0.245 m、高 0.53 m、下俯 0.75 rad。
        const double c = std::cos(0.75), s = std::sin(0.75);
        double left = -1.0, right = 1.0, front_sum = 0.0;
        int count = 0;
        for (unsigned v = 0; v < im.height; v += 2)
        {
            for (unsigned u = 0; u < im.width; u += 2)
            {
                float depth;
                std::memcpy(&depth, &im.data[v * im.step + u * sizeof(float)], sizeof(float));
                if (!std::isfinite(depth) || depth <= 0)
                    continue;
                const double down = (v - k[5]) * depth / k[4];
                const double forward = 0.245 + c * depth - s * down;
                const double lateral = -(u - k[2]) * depth / k[0];
                const double height = 0.53 - s * depth - c * down;

                // 只取箱子侧面中间一段，排除地面、顶面、机械臂和远排箱子。
                if (height < 0.05 || height > 0.17 || forward < 0.50 ||
                    forward > 1.05 || std::abs(lateral) > 0.40)
                    continue;
                left = std::max(left, lateral);
                right = std::min(right, lateral);
                front_sum += forward;
                ++count;
            }
        }
        if (count < 100 || left - right < 0.16 || left - right > 0.29)
            return false;
        x = front_sum / count + 0.10;  // 可见面到箱心约半个箱长
        y = (left + right) / 2.0;
        return true;
    }
};

/*
模块作用总结
观察时从深度图估算箱心，修正左右偏差。接近时箱子会逐渐离开视野，
所以直行阶段改用里程计测量已走距离。成功、失败和被中断都会发停车指令。
*/
```

## 5. [src/pickup.cpp](src/pickup.cpp)

先看注册五种节点的五行，再看主循环处理反馈并推进树。一个 pickup 进程只跑一遍树。

```cpp
#include <csignal>
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "actions.hpp"
#include "align_box.hpp"

// Ctrl+C 先通知主循环停止，给正在执行的行为一次取消或停车的机会。
volatile std::sig_atomic_t stop_requested = 0;

int run()
{
    using namespace std::chrono_literals;
    auto robot = std::make_shared<Robot>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(robot);
    rclcpp::WallRate rate(50);

    // 把 XML 标签和 C++ 类对应起来。最后的参数让它们共用同一台机器人。
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<DriveTo>("DriveTo", robot);
    factory.registerNodeType<WaitStopped>("WaitStopped", robot);
    factory.registerNodeType<AlignBox>("AlignBox", robot);
    factory.registerNodeType<MoveArm>("MoveArm", robot);
    factory.registerNodeType<Grip>("Grip", robot);
    const auto share = ament_index_cpp::get_package_share_directory("training_mission");
    auto tree = factory.createTreeFromFile(share + "/config/pickup.xml");

    // 启动准备有独立的墙钟超时。即使没有 /clock，也能提示用户检查仿真。
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (rclcpp::ok() && !stop_requested)
    {
        executor.spin_some();
        if (robot->now().nanoseconds() > 0 && robot->fresh_odom() && robot->have_seal &&
            robot->nav->action_server_is_ready() && robot->arm->action_server_is_ready() &&
            robot->suction->service_is_ready())
            break;
        if (std::chrono::steady_clock::now() > deadline)
        {
            RCLCPP_ERROR(robot->get_logger(), "接口未就绪，请检查仿真、控制器和 Nav2");
            return 1;
        }
        rate.sleep();
    }
    if (stop_requested || !rclcpp::ok())
        return 1;
    if (robot->sealed)
    {
        RCLCPP_ERROR(robot->get_logger(), "任务未启动，请使用未吸附的新场地");
        return 1;
    }

    const auto start = robot->now();
    while (rclcpp::ok() && !stop_requested)
    {
        executor.spin_some();                    // 先收 ROS 反馈
        const auto state = tree.tickExactlyOnce();  // 再让任务树检查当前步骤
        if (state == Status::SUCCESS)
        {
            RCLCPP_INFO(robot->get_logger(), "取货成功，保持吸附。取货用时 %.2f 仿真秒",
                        (robot->now() - start).seconds());
            return 0;
        }
        if (state == Status::FAILURE)
            return 1;
        rate.sleep();
    }
    tree.haltTree();
    return 1;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::SigTerm);
    std::signal(SIGINT, [](int) { stop_requested = 1; });
    const int result = run();
    rclcpp::shutdown();
    return result;
}

/*
模块作用总结
注册五种自定义行为，加载任务树，接收 ROS 反馈并逐次推进任务。
计时从第一次执行树开始，本节只统计取货阶段，吸住并抬升后退出程序。
*/
```

## 6. [package.xml](package.xml)

声明依赖。nav2_msgs 和 control_msgs 提供两种 Action，nav_msgs 提供里程计，geometry_msgs 提供带时间戳的速度，sensor_msgs 提供相机消息。吸盘继续使用 std_srvs 和 std_msgs。

```xml
<?xml version="1.0"?>
<package format="3">
  <name>training_mission</name>
  <version>0.1.0</version>
  <description>Task-level behavior tree for the training robot.</description>
  <maintainer email="training@example.org">Training maintainers</maintainer>
  <license>Apache-2.0</license>
  <buildtool_depend>ament_cmake</buildtool_depend>
  <depend>ament_index_cpp</depend>
  <depend>behaviortree_cpp</depend>
  <depend>rclcpp</depend>
  <depend>rclcpp_action</depend>
  <depend>nav2_msgs</depend>
  <depend>nav_msgs</depend>
  <depend>geometry_msgs</depend>
  <depend>sensor_msgs</depend>
  <depend>control_msgs</depend>
  <depend>trajectory_msgs</depend>
  <depend>std_srvs</depend>
  <depend>std_msgs</depend>
  <exec_depend>training_navigation</exec_depend>
  <export><build_type>ament_cmake</build_type></export>
</package>

<!-- 模块作用总结
  声明行为树、ROS 2 客户端和消息依赖。运行时沿用上一课的导航启动入口。
-->
```

## 7. [CMakeLists.txt](CMakeLists.txt)

编译入口是 pickup.cpp，其他三个头文件通过 include 一起参与编译。把程序安装到 lib，把树安装到 share。说明文档和动图可以略过。

```cmake
cmake_minimum_required(VERSION 3.16)
project(training_mission)

find_package(ament_cmake REQUIRED)
set(dependencies
  ament_index_cpp behaviortree_cpp rclcpp rclcpp_action
  nav2_msgs nav_msgs geometry_msgs sensor_msgs
  control_msgs trajectory_msgs std_srvs std_msgs)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(pickup src/pickup.cpp)
target_compile_features(pickup PRIVATE cxx_std_17)
ament_target_dependencies(pickup ${dependencies})
install(TARGETS pickup DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md pickup.gif PICKUP_GUIDE.md DESTINATION share/${PROJECT_NAME} OPTIONAL)
ament_package()

# 模块作用总结
# 逐个查找依赖，编译 pickup，安装可执行程序、任务树和本课说明。
```

## 8. 编译并检查安装

在新终端中逐行运行。下面的构建命令同时覆盖上一课的本地依赖。

```bash
cd ~/workspace/training_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to training_mission
```

等到构建成功，再执行下面两行。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 pkg executables training_mission
```

看到 `training_mission pickup` 就表示 ROS 2 可以找到它。

## 9. 运行

终端一先关闭旧仿真，再执行下面两行。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 launch training_navigation navigation.launch.py gui:=true rviz:=false
```

终端二检查导航器。

```bash
source ~/workspace/training_ws/install/setup.bash
ros2 lifecycle get /bt_navigator
```

确认输出为 `active [3]` 后再运行一次任务。

```bash
ros2 run training_mission pickup
```

观察取货成功日志和箱子离地。再次测试需要重启仿真。
