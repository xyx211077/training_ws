#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include "robot.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

// 用前轴中点作为路径参考点。四轮底盘在这个场地里转弯时，前轮横向滑动较小。
struct FieldPose
{
    double x = -0.4 + 0.185, y = 0, yaw = 0;
    static constexpr double axle = 0.185;
    static constexpr double reach = 0.445 - axle;

    void advance(double v, double w, double dt)
    {
        x += v * dt * std::cos(yaw + w * dt / 2);
        y += v * dt * std::sin(yaw + w * dt / 2);
        yaw = std::remainder(yaw + w * dt, 2 * M_PI);
    }
};

class WallTracker
{
    using Cloud = sensor_msgs::msg::PointCloud2;
    struct Ray { double x, y; };
    struct Row
    {
        // 每个匹配点提供一个方程，平移修正 + 杠杆臂 * 角度修正 = 到墙的距离。
        double n = 0, arm = 0, gap = 0, aa = 0, ag = 0;
        void add(double a, double g)
        {
            ++n;
            arm += a;
            gap += g;
            aa += a * a;
            ag += a * g;
        }
    };
    FieldPose pose_;
    rclcpp::Time stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Subscription<Cloud>::SharedPtr lidar_;
    Robot &robot_;

    // 用场地四壁修正里程计漂移。入口处的短墙背面与正面相差一个壁厚。
    static bool fit(FieldPose &p, const std::vector<Ray> &rays, double gate)
    {
        const double c = std::cos(p.yaw), s = std::sin(p.yaw);
        Row x, y;
        for (const auto &r : rays)
        {
            double dx = c * r.x - s * r.y, dy = s * r.x + c * r.y;
            double px = p.x + dx, py = p.y + dy;
            double gx = (px > 3 ? 6.0 : (p.x < 0 ? -0.06 : 0.0)) - px;
            double gy = std::copysign(2.0, py) - py;
            if (px < 3 && std::abs(py) < 0.49)
                gx = 100;  // 出入口没有墙
            if (std::abs(gx) < gate && std::abs(gx) < std::abs(gy))
                x.add(-dy, gx);
            else if (std::abs(gy) < gate)
                y.add(dx, gy);
        }
        if (x.n < 5 || y.n < 6)
            return false;
        // 消去两个平移量，再用点到围墙的误差求航向修正。
        double weight = x.aa - x.arm * x.arm / x.n + y.aa - y.arm * y.arm / y.n;
        if (weight < 1.0)
            return false;
        double angle = (x.ag - x.arm * x.gap / x.n + y.ag - y.arm * y.gap / y.n) / weight;
        p.x += (x.gap - x.arm * angle) / x.n;
        p.y += (y.gap - y.arm * angle) / y.n;
        p.yaw += angle;
        return true;
    }

    void update(const Cloud &cloud)
    {
        rclcpp::Time time(cloud.header.stamp);
        if (time <= stamp_)
            return;
        std::vector<Ray> rays;
        sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
        for (; x != x.end(); ++x, ++y, ++z)
        {
            // 高度只取 0.30～0.60 m，排除箱子、挡杆、地面和近处机械臂。
            if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z) ||
                *z < -0.10 || *z > 0.20 || std::hypot(*x, *y) < 0.35)
                continue;
            rays.push_back({*x - 0.06 - FieldPose::axle, *y});
        }
        auto next = predict(time);
        for (double gate : {0.26, 0.13, 0.055, 0.032})
            if (!fit(next, rays, gate))
                return;
        pose_ = next;
        stamp_ = time;
    }

public:
    explicit WallTracker(Robot &r) : robot_(r)
    {
        lidar_ = r.create_subscription<Cloud>("/training/lidar/points", rclcpp::SensorDataQoS(),
            [this](Cloud::ConstSharedPtr cloud) { update(*cloud); });
    }

    bool ready() const
    {
        return stamp_.nanoseconds() > 0 && std::abs((robot_.now() - stamp_).seconds()) < 0.35;
    }

    FieldPose predict(const rclcpp::Time &now) const
    {
        auto p = pose_;
        if (robot_.odom && stamp_.nanoseconds() > 0)
        {
            const auto &v = robot_.odom->twist.twist;
            // 雷达 10 Hz，两帧之间用轮速补偿，转向系数来自空载转弯测试。
            p.advance(v.linear.x, 0.88 * v.angular.z, std::clamp((now - stamp_).seconds(), 0., 0.35));
        }
        return p;
    }
};

// 模块作用总结
// 按已知墙面拟合激光点云，再结合轮速估计前轴位置和朝向。只读机器人传感器。
