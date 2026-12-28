#include <csignal>
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "behaviortree_cpp/bt_factory.h"
#include "control_msgs/msg/joint_trajectory_controller_state.hpp"
#include "actions.hpp"
#include "route.hpp"

volatile std::sig_atomic_t interrupted = 0;

int run_delivery()
{
    using namespace std::chrono_literals;
    auto robot = std::make_shared<Robot>("delivery");
    auto tracker = std::make_shared<WallTracker>(*robot);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(robot);
    rclcpp::WallRate rate(60);
    BT::BehaviorTreeFactory factory;
    factory.registerNodeType<Route>("Route", robot, tracker);
    factory.registerNodeType<WaitStopped>("WaitStopped", robot);
    factory.registerNodeType<MoveArm>("MoveArm", robot);
    factory.registerNodeType<Grip>("Grip", robot);
    auto tree = factory.createTreeFromFile(
        ament_index_cpp::get_package_share_directory("training_mission") + "/config/delivery.xml");

    // 准备时间不计入成绩。正式运行从树第一次 tick 开始。
    // Action 接口可能在控制器激活前就出现。等到控制器真正发布四关节反馈再并行起步。
    using ArmState = control_msgs::msg::JointTrajectoryControllerState;
    bool arm_ready = false;
    auto arm_state = robot->create_subscription<ArmState>(
        "/arm_controller/controller_state", rclcpp::SensorDataQoS(),
        [&arm_ready](ArmState::ConstSharedPtr state) { arm_ready = state->feedback.positions.size() == 4; });
    auto deadline = std::chrono::steady_clock::now() + 50s;
    while (rclcpp::ok() && !interrupted)
    {
        executor.spin_some();
        if (tracker->ready() && robot->fresh_odom() && robot->still_count >= 10 &&
            robot->have_seal && arm_ready && robot->arm->action_server_is_ready() &&
            robot->suction->service_is_ready() && robot->velocity->get_subscription_count() > 0)
            break;
        if (std::chrono::steady_clock::now() > deadline)
        {
            RCLCPP_ERROR(robot->get_logger(), "请检查激光雷达、仿真时钟、吸盘和控制器");
            return 1;
        }
        rate.sleep();
    }
    arm_state.reset();
    const auto pose = tracker->predict(robot->now());
    if (robot->sealed || std::hypot(pose.x + 0.215, pose.y) > 0.08 || std::abs(pose.yaw) > 0.1)
    {
        RCLCPP_ERROR(robot->get_logger(), "请重新从默认入口空载启动");
        return 1;
    }

    int completed = 0;
    auto start = robot->now();
    RCLCPP_INFO(robot->get_logger(), "开始前排四块搬运，仿真时间 %.3f", start.seconds());
    while (rclcpp::ok() && !interrupted)
    {
        executor.spin_some();
        auto status = tree.tickExactlyOnce();
        if (robot->release_count != completed)
        {
            completed = robot->release_count;
            RCLCPP_INFO(robot->get_logger(), "收到释放反馈 %d/4，累计用时 %.3f 仿真秒",
                completed, (robot->last_release - start).seconds());
        }
        if (status == Status::SUCCESS)
        {
            if (completed != 4 || robot->sealed)
                break;
            RCLCPP_INFO(robot->get_logger(), "四次释放已确认，搬运用时 %.3f 仿真秒",
                (robot->last_release - start).seconds());
            return 0;
        }
        if (status == Status::FAILURE)
            break;
        rate.sleep();
    }
    if (rclcpp::ok())
    {
        tree.haltTree();
        robot->drive(0, 0);
        auto p = tracker->predict(robot->now());
        RCLCPP_ERROR(robot->get_logger(), "任务中止，前轴 (%.3f,%.3f) 朝向 %.3f",p.x,p.y,p.yaw);
    }
    return 1;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    std::signal(SIGINT, [](int) { interrupted = 1; });
    std::signal(SIGTERM, [](int) { interrupted = 1; });
    int result = run_delivery();
    rclcpp::shutdown();
    return result;
}

// 模块作用总结
// 准备传感器和控制接口，执行四物资行为树，从首次执行计时到最后一次确认释放。
