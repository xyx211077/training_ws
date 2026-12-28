cmake_minimum_required(VERSION 3.16)
project(training_navigation)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(costmap_node src/costmap_node.cpp)
target_link_libraries(costmap_node PRIVATE
  nav2_costmap_2d::nav2_costmap_2d_core pluginlib::pluginlib rclcpp::rclcpp)

add_executable(plan_goal src/plan_goal.cpp)
ament_target_dependencies(plan_goal rclcpp rclcpp_action geometry_msgs nav2_msgs nav_msgs)

install(TARGETS costmap_node plan_goal DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz demo
  DESTINATION share/${PROJECT_NAME}
)
install(FILES README.md PLANNER_GUIDE.md FOLLOW_GUIDE.md NAVIGATION_GUIDE.md scan_example.png DESTINATION share/${PROJECT_NAME})

ament_package()

# 模块作用总结
# 编译独立代价地图入口和目标点客户端，把启动文件、参数、RViz 视图和说明安装到 share/training_navigation。
# ros2 launch 和 FindPackageShare 都通过这个安装目录找文件。
