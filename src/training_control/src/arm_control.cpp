// A4 自动抓取。请在新启动的 spawn:=pickup 工位、底盘静止时运行一次。
#include <chrono>
#include <memory>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

class ArmControlNode : public rclcpp::Node
{
public:
    using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
    using ArmClient = rclcpp_action::Client<FollowJointTrajectory>;
    using SetBool = std_srvs::srv::SetBool;
    using Bool = std_msgs::msg::Bool;

    ArmControlNode() : Node("arm_control_node")
    {
        action_client_ = rclcpp_action::create_client<FollowJointTrajectory>(
            this, "/arm_controller/follow_joint_trajectory");
        suction_client_ = this->create_client<SetBool>("/suction/set");
        sealed_sub_ = this->create_subscription<Bool>(
            "/suction/sealed", rclcpp::QoS(1).transient_local(),
            [this](Bool::ConstSharedPtr msg) { on_sealed(msg->data); });

        // 启动时先确认两个接口都能使用。构造函数返回后由 spin 处理第一条密封消息。
        if (!action_client_->wait_for_action_server(std::chrono::seconds(10)) ||
            !suction_client_->wait_for_service(std::chrono::seconds(10)))
        {
            fail("机械臂或吸盘服务未就绪，请检查仿真后重启节点");
            return;
        }

        // 这个定时器只负责报告超时，绝不按时间触发抬升。
        timeout_ = this->create_wall_timer(std::chrono::seconds(5), [this]() {
            timeout_->cancel();
            if (state_ == State::WAIT_INITIAL)
            {
                fail("未收到吸盘初始状态，请检查 /suction/sealed");
            }
            else if (state_ == State::WAIT_SEAL)
            {
                fail("5 秒内未确认吸附，保持接近姿态并请求关闭吸盘");
                set_suction(false);
            }
        });
    }

private:
    // 状态机记录当前进行到哪一步。只有 WAIT_SEAL 可以进入 LIFTING。
    enum class State { WAIT_INITIAL, APPROACHING, WAIT_SEAL, LIFTING, DONE, FAILED };
    State state_ = State::WAIT_INITIAL;
    bool suction_ok_ = false;  // 服务端是否已确认开关请求
    bool sealed_ = false;      // 最近一次密封话题的值

    ArmClient::SharedPtr action_client_;
    rclcpp::Client<SetBool>::SharedPtr suction_client_;
    rclcpp::Subscription<Bool>::SharedPtr sealed_sub_;
    rclcpp::TimerBase::SharedPtr timeout_;

    void fail(const char *reason)
    {
        state_ = State::FAILED;
        RCLCPP_ERROR(this->get_logger(), "%s", reason);
    }

    // 1. 话题回调。transient_local 会让新订阅者收到插件保存的最近状态。
    void on_sealed(bool sealed)
    {
        sealed_ = sealed;
        RCLCPP_INFO(this->get_logger(), "吸附状态：%s", sealed_ ? "已吸住" : "未吸住");

        if (state_ == State::WAIT_INITIAL)
        {
            timeout_->cancel();
            if (sealed_)
            {
                fail("启动时已有物资被吸住，请先复位仿真");
                return;
            }
            send_trajectory(State::APPROACHING);
        }
        else if (state_ == State::WAIT_SEAL)
        {
            try_lift();
        }
        else if (state_ == State::LIFTING && !sealed_)
        {
            fail("抬升过程中丢失密封，抓取失败");
        }
    }

    // 2. 接近成功后请求打开吸盘。服务回复和密封话题的到达顺序不固定。
    void set_suction(bool enabled)
    {
        auto request = std::make_shared<SetBool::Request>();
        request->data = enabled;
        suction_client_->async_send_request(
            request, [this, enabled](rclcpp::Client<SetBool>::SharedFuture future) {
                auto response = future.get();
                if (!response->success)
                {
                    fail(response->message.c_str());
                    return;
                }
                RCLCPP_INFO(this->get_logger(), "开关请求成功：%s", response->message.c_str());
                if (enabled && state_ == State::WAIT_SEAL)
                {
                    suction_ok_ = true;
                    try_lift();
                }
            });
    }

    // 3. 两个回调都可以调用这里。发送前先检查阶段、服务回复和真实密封反馈。
    void try_lift()
    {
        if (state_ != State::WAIT_SEAL || !suction_ok_ || !sealed_)
        {
            return;
        }
        timeout_->cancel();
        send_trajectory(State::LIFTING);
    }

    // 4. 接近和抬升共用一个发送函数，每次只发送当前阶段的目标。
    void send_trajectory(State phase)
    {
        state_ = phase;  // 立刻更新阶段，后续密封消息不会重复触发抬升。
        FollowJointTrajectory::Goal goal;
        goal.trajectory.joint_names = {
            "arm_1_joint", "arm_2_joint", "arm_3_joint", "arm_4_joint"
        };

        trajectory_msgs::msg::JointTrajectoryPoint above;
        above.positions = {0.0, 0.625, -0.550, 1.496};
        above.velocities = {0.0, 0.0, 0.0, 0.0};

        if (phase == State::APPROACHING)
        {
            // 第一条轨迹只负责到上方和下降。完成后控制器保持最后的姿态。
            above.time_from_start.sec = 3;
            auto approach = above;
            approach.positions = {0.0, 0.826, -0.306, 1.051};
            approach.time_from_start.sec = 5;
            goal.trajectory.points = {above, approach};
            RCLCPP_INFO(this->get_logger(), "发送接近轨迹");
        }
        else
        {
            // 第二条轨迹从 0 重新计时，2 秒回到上方。
            above.time_from_start.sec = 2;
            goal.trajectory.points = {above};
            RCLCPP_INFO(this->get_logger(), "已确认吸附，发送抬升轨迹");
        }

        ArmClient::SendGoalOptions options;
        options.goal_response_callback = [this](auto handle) {
            if (!handle)
            {
                fail("控制器拒绝了轨迹");
            }
        };

        // 按值捕获 phase，回调执行时仍然知道这条回复属于哪段轨迹。
        options.result_callback = [this, phase](const auto & response) {
            if (state_ != phase)
            {
                return;  // 例如中途丢失密封，迟到的 Action 成功结果不能覆盖失败状态。
            }
            const auto & result = response.result;
            if (response.code != rclcpp_action::ResultCode::SUCCEEDED || !result ||
                result->error_code != FollowJointTrajectory::Result::SUCCESSFUL)
            {
                fail("轨迹未成功完成，停止后续步骤");
                if (result)
                {
                    RCLCPP_ERROR(this->get_logger(), "error_code=%d，%s",
                                 result->error_code, result->error_string.c_str());
                }
                return;
            }

            if (phase == State::APPROACHING)
            {
                RCLCPP_INFO(this->get_logger(), "接近成功，开启吸盘并等待密封");
                state_ = State::WAIT_SEAL;
                timeout_->reset();
                set_suction(true);
            }
            else
            {
                state_ = State::DONE;
                RCLCPP_INFO(this->get_logger(), "抬升成功，error_code=0，保持吸附");
            }
        };
        action_client_->async_send_goal(goal, options);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmControlNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

/*
模块作用总结
1. 启动时检查吸盘状态，发送第一条轨迹到达物资块顶面附近。
2. 接近成功才开吸盘，等服务确认且密封为 true 后发第二条轨迹。
3. 等待吸附超时就请求关闭吸盘，不抬升。成功时保持吸附，便于观察。
4. spin 处理各个回调。每次启动只抓取一次，Ctrl+C 退出节点不会自动释放物资。
*/
