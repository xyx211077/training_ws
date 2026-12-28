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
    bool loaded_ = false;

public:
    using SendGoal::SendGoal;

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<std::string>("phase"), BT::InputPort<bool>("fast", false, "连续搬运")};
    }

    Status onStart() override
    {
        const auto phase = getInput<std::string>("phase").value();
        if (phase != "prepare" && phase != "approach" && phase != "lift" && phase != "lower" && phase != "clear")
            return fail("未知机械臂动作");
        lifting_ = phase == "prepare" || phase == "lift" || phase == "clear";
        loaded_ = phase == "lift" || phase == "lower";
        const bool fast = getInput<bool>("fast").value();
        // 下降、抬升与放置、收臂的载货状态由任务阶段决定。
        if (!robot_->fresh_odom() || robot_->still_count < 10 || robot_->sealed != loaded_)
            return fail("底盘未停稳或吸盘状态与本阶段不符");

        // 复用 A4 的四个关节和两组姿态。每条新轨迹都从 0 秒重新计时。
        Trajectory::Goal goal;
        goal.trajectory.joint_names = {"arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint"};
        trajectory_msgs::msg::JointTrajectoryPoint above;
        above.positions = {0.0, 0.625, -0.550, 1.496};
        above.velocities = {0.0, 0.0, 0.0, 0.0};
        auto down = above;
        down.positions = {0.0, 0.826, -0.306, 1.051};
        // 四箱任务在出入口行驶时先抬到上方。每次释放后边后退边收臂。
        // 单箱任务仍从零位经过上方点再下降。
        above.time_from_start = rclcpp::Duration::from_seconds(fast ? 0.45 : (lifting_ ? 2.0 : 3.0));
        down.time_from_start = rclcpp::Duration::from_seconds(fast ? 0.45 : 5.0);
        if (phase == "prepare")
        {
            above.time_from_start = rclcpp::Duration::from_seconds(1.45);
            goal.trajectory.points = {above};
        }
        else if (lifting_)
            goal.trajectory.points = {above};
        else if (phase == "lower" || fast)
            goal.trajectory.points = {down};
        else
            goal.trajectory.points = {above, down};
        RCLCPP_INFO(robot_->get_logger(), "机械臂动作 %s", phase.c_str());
        return send(robot_->arm, goal, 10.0);
    }

    Status onRunning() override
    {
        if (loaded_ && !robot_->sealed)
        {
            onHalted();
            return fail("机械臂运动时丢失密封");
        }
        return SendGoal::onRunning();
    }
};

class Grip : public Step
{
    bool enable_ = true;
public:
    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<bool>("enable", true, "开启或释放")};
    }

    using Step::Step;

    Status onStart() override
    {
        enable_ = getInput<bool>("enable").value();
        if (robot_->sealed == enable_ || !robot_->fresh_odom() || robot_->still_count < 10)
            return fail("吸盘初始状态不符或底盘未停稳");
        start_ = robot_->now();
        robot_->set_suction(enable_);
        return Status::RUNNING;
    }

    Status onRunning() override
    {
        using namespace std::chrono_literals;
        if (elapsed() > 5.0)
        {
            onHalted();
            return fail("5 秒内未确认吸盘状态变化");
        }

        // 服务回复和密封话题可能先后到达，两者都满足才让 Sequence 继续。
        if (robot_->reply.wait_for(0s) != std::future_status::ready)
            return Status::RUNNING;
        if (!robot_->reply.get()->success)
        {
            onHalted();
            return fail("吸盘开关请求失败");
        }
        if (robot_->sealed != enable_)
            return Status::RUNNING;
        RCLCPP_INFO(robot_->get_logger(), "吸盘服务成功，sealed=%s", enable_ ? "true" : "false");
        return Status::SUCCESS;
    }

    void onHalted() override
    {
        if (enable_ && rclcpp::ok())
            robot_->set_suction(false);
    }
};

/*
模块作用总结
DriveTo 发导航目标，MoveArm 发关节轨迹。两者共用 SendGoal 检查接单和最终结果。
Grip 通过服务开关吸盘，再确认密封反馈。动作顺序由对应任务树决定。
*/
