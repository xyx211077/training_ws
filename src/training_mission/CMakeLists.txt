cmake_minimum_required(VERSION 3.16)
project(training_mission)

find_package(ament_cmake REQUIRED)
set(dependencies
  ament_index_cpp behaviortree_cpp rclcpp rclcpp_action
  nav2_msgs nav_msgs geometry_msgs sensor_msgs
  control_msgs trajectory_msgs std_srvs std_msgs)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(pickup src/pickup.cpp)
target_compile_features(pickup PRIVATE cxx_std_17)
ament_target_dependencies(pickup ${dependencies})
add_executable(delivery src/delivery.cpp)
target_compile_features(delivery PRIVATE cxx_std_17)
ament_target_dependencies(delivery ${dependencies})
install(TARGETS pickup delivery DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md delivery.gif pickup.gif PICKUP_GUIDE.md DESTINATION share/${PROJECT_NAME} OPTIONAL)
ament_package()

# 模块作用总结
# 逐个查找依赖，编译 pickup 和 delivery，安装可执行程序、任务树和本课说明。
