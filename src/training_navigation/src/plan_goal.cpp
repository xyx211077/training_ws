#include <memory>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Pose = geometry_msgs::msg::PoseStamped;
using Plan = nav2_msgs::action::ComputePathToPose;
using Follow = nav2_msgs::action::FollowPath;
using PlanHandle = rclcpp_action::ClientGoalHandle<Plan>;
using FollowHandle = rclcpp_action::ClientGoalHandle<Follow>;

class PlanGoal : public rclcpp::Node
{
public:
  PlanGoal() : Node("plan_goal")
  {
    // 第六步默认只画线。第七步额外建立跟踪客户端。
    follow_path_ = declare_parameter<bool>("follow_path", false);
    client_ = rclcpp_action::create_client<Plan>(this, "/compute_path_to_pose");
    if (follow_path_) {
      follower_ = rclcpp_action::create_client<Follow>(this, "/follow_path");
      RCLCPP_INFO(get_logger(), "已开启跟踪，选点后仿真底盘会移动");
    }
    subscription_ = create_subscription<Pose>(
      "/goal_pose", 1, [this](const Pose & pose) {request_plan(pose);});
  }

private:
  void request_plan(const Pose & pose)
  {
    // 只处理一个目标，避免行驶中误点覆盖当前任务。
    if (busy_) {
      RCLCPP_WARN(get_logger(), "任务进行中，已忽略新目标，请等本次任务结束");
      return;
    }
    if (!client_->action_server_is_ready() ||
      (follow_path_ && !follower_->action_server_is_ready()))
    {
      RCLCPP_WARN(get_logger(), "服务还未就绪，请等待节点激活后重新选点");
      return;
    }

    Plan::Goal request;
    request.goal = pose;
    request.use_start = false;
    request.planner_id = "GridBased";

    rclcpp_action::Client<Plan>::SendGoalOptions options;
    options.goal_response_callback = [this](PlanHandle::SharedPtr handle) {
        if (!handle) {
          busy_ = false;
          RCLCPP_WARN(get_logger(), "规划请求被拒绝，请确认 planner_server 已激活");
        }
      };
    options.result_callback = [this](const PlanHandle::WrappedResult & reply) {
        const auto & result = *reply.result;
        if (reply.code != rclcpp_action::ResultCode::SUCCEEDED || result.path.poses.empty()) {
          busy_ = false;
          if (result.error_code == Plan::Result::NO_VALID_PATH) {
            RCLCPP_WARN(get_logger(), "找不到可行路径（208），请在空地上重新选点");
          } else {
            RCLCPP_WARN(get_logger(), "规划失败，错误码 %u %s",
              static_cast<unsigned>(result.error_code), result.error_msg.c_str());
          }
          return;
        }

        const auto & end = result.path.poses.back().pose.position;
        RCLCPP_INFO(get_logger(), "规划成功，共 %zu 个路径点，终点 (%.2f, %.2f)",
          result.path.poses.size(), end.x, end.y);
        // 两个 Action 的连接点。把本次规划的结果直接传给控制器。
        if (follow_path_) {
          request_follow(result.path);
        } else {
          busy_ = false;
        }
      };
    busy_ = true;
    client_->async_send_goal(request, options);
  }

  void request_follow(const nav_msgs::msg::Path & path)
  {
    // 路径包含按顺序排列的位姿。三个名字分别对应 controller.yaml 的插件。
    Follow::Goal request;
    request.path = path;
    request.controller_id = "FollowPath";
    request.goal_checker_id = "goal_checker";
    request.progress_checker_id = "progress_checker";

    rclcpp_action::Client<Follow>::SendGoalOptions options;
    options.goal_response_callback = [this](FollowHandle::SharedPtr handle) {
        if (!handle) {
          busy_ = false;
          RCLCPP_WARN(get_logger(), "跟踪请求被拒绝，请确认 controller_server 已激活");
        } else {
          RCLCPP_INFO(get_logger(), "控制器已接受路径，开始跟踪");
        }
      };
    // 控制器持续反馈，每隔约两秒打印一次，方便观察剩余路程。
    options.feedback_callback = [this](
      FollowHandle::SharedPtr, const std::shared_ptr<const Follow::Feedback> feedback) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
          "剩余路径约 %.2f m", feedback->distance_to_goal);
      };
    options.result_callback = [this](const FollowHandle::WrappedResult & reply) {
        busy_ = false;
        if (reply.code == rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_INFO(get_logger(), "跟踪成功，已满足到达条件");
        } else {
          RCLCPP_WARN(get_logger(), "跟踪未完成，错误码 %u %s",
            static_cast<unsigned>(reply.result->error_code), reply.result->error_msg.c_str());
        }
      };
    follower_->async_send_goal(request, options);
  }

  bool follow_path_;
  bool busy_ = false;
  rclcpp_action::Client<Plan>::SharedPtr client_;
  rclcpp_action::Client<Follow>::SharedPtr follower_;
  rclcpp::Subscription<Pose>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlanGoal>());
  rclcpp::shutdown();
  return 0;
}

// 模块作用总结
// 收到 /goal_pose 后请求规划。第六步到此结束，第七步将成功返回的路径交给 /follow_path。
// 控制器负责发送速度，客户端只接收进度与结果。任务结束之前忽略新的目标。
