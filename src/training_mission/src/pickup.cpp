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
