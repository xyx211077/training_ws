#include <cmath>
#include <memory>

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace training_sim
{
using gz::sim::Entity;
using gz::sim::EntityComponentManager;
using gz::sim::kNullEntity;

class SuctionSystem final : public gz::sim::System, public gz::sim::ISystemConfigure,
  public gz::sim::ISystemPreUpdate
{
public:
  void Configure(
    const Entity & robot, const std::shared_ptr<const sdf::Element> &,
    EntityComponentManager & ecm, gz::sim::EventManager &) override
  {
    tip_ = gz::sim::Model(robot).LinkByName(ecm, "suction_tip");
    if (tip_ == kNullEntity) {
      gzerr << "SuctionSystem requires the suction_tip link to be preserved\n";
      return;
    }
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr);
    const auto options = rclcpp::NodeOptions()
      .context(context_).append_parameter_override("use_sim_time", true);
    node_ = std::make_shared<rclcpp::Node>("training_suction", options);
    sealed_ = node_->create_publisher<std_msgs::msg::Bool>(
      "/suction/sealed", rclcpp::QoS(1).transient_local());
    service_ = node_->create_service<std_srvs::srv::SetBool>(
      "/suction/set",
      [this](std_srvs::srv::SetBool::Request::SharedPtr request,
      std_srvs::srv::SetBool::Response::SharedPtr response) {
        enabled_ = request->data;
        response->success = true;
        response->message = enabled_ ? "Suction enabled" : "Suction disabled";
      });
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    publish_sealed(false);
  }

  void PreUpdate(const gz::sim::UpdateInfo & info, EntityComponentManager & ecm) override
  {
    if (!node_) {
      return;
    }
    executor_->spin_some();
    if (info.paused) {
      return;
    }

    if (joint_ != kNullEntity &&
      (!enabled_ || !ecm.HasEntity(joint_) || !ecm.HasEntity(block_link_)))
    {
      if (ecm.HasEntity(joint_)) {
        ecm.RequestRemoveEntity(joint_);
      }
      joint_ = kNullEntity;
      block_link_ = kNullEntity;
      publish_sealed(false);
    }
    if (!enabled_ || joint_ != kNullEntity) {
      return;
    }

    block_link_ = find_block(ecm);
    if (block_link_ == kNullEntity) {
      return;
    }

    joint_ = ecm.CreateEntity();
    ecm.CreateComponent(
      joint_, gz::sim::components::DetachableJoint({tip_, block_link_, "fixed"}));
    publish_sealed(true);
  }

private:
  Entity find_block(const EntityComponentManager & ecm) const
  {
    using gz::sim::components::Model;
    using gz::sim::components::Name;
    const auto tip_pose = gz::sim::worldPose(tip_, ecm);
    Entity candidate = kNullEntity;
    ecm.Each<Model, Name>(
      [&](const Entity & model, const Model *, const Name * name) {
        if (name->Data().rfind("cargo_", 0) != 0) {
          return true;
        }
        const auto link = gz::sim::Model(model).LinkByName(ecm, "body");
        if (link != kNullEntity && can_seal(tip_pose, gz::sim::worldPose(link, ecm))) {
          candidate = link;
          return false;
        }
        return true;
      });
    return candidate;
  }

  static bool can_seal(const gz::math::Pose3d & tip_pose, const gz::math::Pose3d & block_pose)
  {
    constexpr double half_block = 0.10;
    constexpr double pad_radius = 0.029;
    constexpr double minimum_gap = 0.001;
    constexpr double maximum_gap = 0.013;
    constexpr double minimum_normal_alignment = 0.98;

    const auto tip_local = block_pose.Rot().RotateVectorReverse(tip_pose.Pos() - block_pose.Pos());
    const auto tip_normal = tip_pose.Rot().RotateVector(gz::math::Vector3d::UnitX);
    const auto top_normal = block_pose.Rot().RotateVector(gz::math::Vector3d::UnitZ);
    const double gap = tip_local.Z() - half_block;

    // Leave a small gap so the detachable joint does not fight interpenetrating collisions.
    return tip_normal.Dot(top_normal) < -minimum_normal_alignment &&
           gap >= minimum_gap && gap <= maximum_gap &&
           std::abs(tip_local.X()) <= half_block - pad_radius &&
           std::abs(tip_local.Y()) <= half_block - pad_radius;
  }

  void publish_sealed(bool value)
  {
    std_msgs::msg::Bool message;
    message.data = value;
    sealed_->publish(message);
  }

  Entity tip_{kNullEntity};
  Entity block_link_{kNullEntity};
  Entity joint_{kNullEntity};
  bool enabled_{false};
  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr sealed_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_;
};

}  // namespace training_sim

GZ_ADD_PLUGIN(
  training_sim::SuctionSystem, gz::sim::System, gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)

// 模块作用总结
// 1. 在 Gazebo 中查找名为 suction_tip 的末端链接和 cargo_ 开头的物资模型。
// 2. 提供 /suction/set 服务，true 开启吸盘，false 释放物资。
// 3. 检查吸盘口与物资顶面的距离、方向和水平位置是否满足吸附条件。
// 4. 吸附成功时创建 detachable fixed joint，让物资跟随吸盘运动。
// 5. 通过瞬态本地话题 /suction/sealed 发布当前密封状态。
