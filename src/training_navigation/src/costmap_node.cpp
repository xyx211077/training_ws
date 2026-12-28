#include <memory>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // 本机 Jazzy 的独立代价地图程序退出时，销毁回调组会触发段错误。
  // 三个层在同一个 layers 库中。先持有库的引用，确保回调组销毁之后再卸载它。
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> layers(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");
  layers.loadLibraryForClass("nav2_costmap_2d::ObstacleLayer");

  // 内层作用域结束时先释放节点，外层的 layers 仍然存在。
  {
    auto costmap = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
    rclcpp::spin(costmap->get_node_base_interface());
  }
  rclcpp::shutdown();
  return 0;
}

// 模块作用总结
// 作为单独演示代价地图的 C++ 入口，管理节点和插件库的释放顺序。
// 地图更新仍由 Nav2 完成。全局图和局部图各运行一次本程序。
