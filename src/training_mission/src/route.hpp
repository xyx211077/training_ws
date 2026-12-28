#pragma once

#include "field_pose.hpp"

// 普通段按前轴位置跟踪，允许在指定的途经点带速转弯。取放段对准目标中心。
class Route : public Step
{
    std::shared_ptr<WallTracker> tracker_;
    double x_, y_, heading_, speed_;  // 地图坐标、车头朝向和本段限速
    bool loaded_, dock_;
    int direction_;
    double exit_heading_, corner_speed_, lead_;  // 出弯方向、弯速、距拐点多远开始转向
    bool cornering_ = false;

    // 控制器限制角加速度。快转时提前刹车，接近目标方向再按角度收敛。
    static double angular(double error)
    {
        const double angle = std::abs(error);
        return std::copysign(std::min({2.20, 6.5 * angle, std::sqrt(8.0 * angle)}), error);
    }

    Status corner(const FieldPose &p)
    {
        // 转弯阶段用距拐点的半径限制绕行，防止定位失准时持续打圈。
        if (std::hypot(x_ - p.x, y_ - p.y) > lead_ + 0.16)
            return stop("偏离转弯区域");
        double turn = std::remainder(exit_heading_ - p.yaw, 2 * M_PI);
        robot_->drive(direction_ * corner_speed_, angular(turn));
        // 下一段仍沿相同的行驶方向前进或倒退，交给它继续修正小角度和横向偏差。
        if (std::abs(turn) > 0.13)
            return Status::RUNNING;
        RCLCPP_INFO(robot_->get_logger(), "连续过弯 (%.3f,%.3f) 朝向 %.3f", p.x, p.y, p.yaw);
        return Status::SUCCESS;
    }

    Status stop(const char *error = nullptr)
    {
        robot_->drive(0, 0);
        return error ? fail(error) : Status::SUCCESS;
    }

public:
    Route(const std::string &name, const BT::NodeConfig &config, std::shared_ptr<Robot> robot,
          std::shared_ptr<WallTracker> tracker)
        : Step(name, config, robot), tracker_(tracker) {}

    static BT::PortsList providedPorts()
    {
        return {BT::InputPort<double>("x"), BT::InputPort<double>("y"),
                BT::InputPort<double>("speed", 0.40, "本段最高线速度，单位 m/s"),
                BT::InputPort<double>("corner_speed", 0.0, "过弯速度，零表示停车"),
                BT::InputPort<double>("exit_heading", 0.0, "出弯朝向，单位度"),
                BT::InputPort<double>("heading"), BT::InputPort<bool>("loaded", false, "载货"),
                BT::InputPort<bool>("dock", false, "对准吸盘口"),
                BT::InputPort<bool>("reverse", false, "倒车")};
    }

    Status onStart() override
    {
        x_ = getInput<double>("x").value();
        y_ = getInput<double>("y").value();
        heading_ = getInput<double>("heading").value() * M_PI / 180;
        speed_ = getInput<double>("speed").value();
        if (!std::isfinite(x_) || !std::isfinite(y_) || !std::isfinite(heading_))
            return stop("无效路点或朝向");
        if (!(speed_ > 0 && speed_ <= 0.95))
            return stop("速度超出允许范围");
        loaded_ = getInput<bool>("loaded").value();
        dock_ = getInput<bool>("dock").value();
        direction_ = getInput<bool>("reverse").value() ? -1 : 1;
        cornering_ = false;
        corner_speed_ = getInput<double>("corner_speed").value();
        exit_heading_ = getInput<double>("exit_heading").value() * M_PI / 180;
        double bend = std::abs(std::remainder(exit_heading_ - heading_, 2 * M_PI));
        if (!std::isfinite(bend) || !(corner_speed_ >= 0 && corner_speed_ <= std::min(0.50, speed_)) ||
            (corner_speed_ > 0 && (dock_ || bend < 0.4 || bend > M_PI / 2 + 0.01)))
            return stop("过弯参数不适用于本段");
        // 转向的加速和减速也占用距离。按 31° 和 90° 两种弯的试跑结果预留切入距离。
        lead_ = corner_speed_ * (bend < 0.8 ? 0.36 : 0.74);
        // 倒车弯中前轴会向弯外滑移。空载以 0.46 m/s 倒转 90° 时实测多走约 24 cm。
        if (corner_speed_ > 0 && direction_ < 0)
        {
            if (loaded_ || std::abs(bend - M_PI / 2) > 0.01 || std::abs(corner_speed_ - 0.46) > 0.001)
                return stop("倒车弯参数超出标定范围");
            lead_ += 0.24;
        }
        start_ = robot_->now();
        RCLCPP_INFO(robot_->get_logger(), "%s%s → (%.3f, %.3f)",
            loaded_ ? "载货" : "空载", dock_ ? "对位" : "行驶", x_, y_);
        return Status::RUNNING;
    }

    Status onRunning() override
    {
        // 分开报告保护条件，现场可据此决定先检查点云、里程计还是路线。
        if (elapsed() > 23)
            return stop("单段行驶超过 23 仿真秒");
        if (!tracker_->ready())
            return stop("围墙定位未就绪或已过期，请检查雷达点云和墙面匹配");
        if (!robot_->fresh_odom())
            return stop("里程计缺失或已过期，请检查 /diff_drive_controller/odom");
        if (robot_->sealed != loaded_)
            return stop("吸盘状态异常，终止行驶");
        auto p = tracker_->predict(robot_->now());
        if (cornering_)
            return corner(p);
        // 目标在行进方向上的剩余距离和左右偏差，均使用地图坐标。
        double dx = x_ - p.x, dy = y_ - p.y;
        double along = dx * std::cos(heading_) + dy * std::sin(heading_);
        double side = dy * std::cos(heading_) - dx * std::sin(heading_);
        double left = direction_ * along;
        double aim = heading_ + std::atan2(direction_ * side, std::max(0.15, left));
        double distance = left;
        if (dock_)
        {
            aim = std::atan2(dy, dx);
            distance = std::hypot(dx, dy) - FieldPose::reach;
        }
        double turn = std::remainder(aim - p.yaw, 2 * M_PI);
        double tolerance = dock_ ? 0.004 : 0.011;
        if (!dock_ && std::abs(side) > 0.16)
            return stop("偏离预设通道");
        if (corner_speed_ > 0 && left <= lead_)
        {
            cornering_ = true;
            return corner(p);
        }
        if ((!dock_ && distance <= tolerance) ||
            (dock_ && std::abs(distance) <= tolerance && std::abs(turn) < 0.018))
        {
            RCLCPP_INFO(robot_->get_logger(), "前轴 (%.3f,%.3f) 朝向 %.3f", p.x, p.y, p.yaw);
            return stop();
        }
        // 以 1.4 m/s² 预留制动距离。途经点减到过弯速度，停车点才减到零。
        double w = angular(turn);
        double remaining = std::max(0.0, std::abs(distance) - lead_);
        double v = std::min({speed_, corner_speed_ + 5.0 * remaining,
                             std::sqrt(corner_speed_ * corner_speed_ + 2.8 * remaining)});
        if (std::abs(turn) > 0.20 || (dock_ && std::abs(distance) < tolerance))
            v = 0;
        // 轮速上限 18 rad/s，半径 0.07 m，半轮距 0.15 m。给纠偏预留余量。
        v = std::min(v, 1.20 - 0.15 * std::abs(w));
        robot_->drive(direction_ * std::copysign(v, distance), w);
        return Status::RUNNING;
    }

    void onHalted() override { robot_->drive(0, 0); }
};

// 模块作用总结
// Route 用雷达和轮速跟踪直道，在指定途经点连续过弯，取放前精确对位停车。
// 各段的方向、目标和先后顺序由 delivery.xml 指定。
