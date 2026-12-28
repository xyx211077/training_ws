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
    explicit Robot(const std::string &node_name = "pickup") : Node(node_name, rclcpp::NodeOptions().append_parameter_override("use_sim_time", true))
    {
        nav = rclcpp_action::create_client<Navigate>(this, "/navigate_to_pose");
        arm = rclcpp_action::create_client<Trajectory>(this, "/arm_controller/follow_joint_trajectory");
        suction = create_client<Switch>("/suction/set");
        velocity = create_publisher<Speed>("/diff_drive_controller/cmd_vel", 1);
        seal_sub = create_subscription<std_msgs::msg::Bool>(
            "/suction/sealed", rclcpp::QoS(1).transient_local(),
            [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
                if (sealed && !msg->data)
                {
                    last_release = now();
                    ++release_count;
                }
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
    int release_count = 0;
    rclcpp::Time last_release{0, 0, RCL_ROS_TIME};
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
