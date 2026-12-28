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
