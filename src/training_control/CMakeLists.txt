cmake_minimum_required(VERSION 3.16)
project(training_control)

find_package(ament_cmake REQUIRED)

# arm_control 是本包编译的客户端，机械臂控制器使用官方插件。
# 查找 ROS2 C++ 节点相关依赖
find_package(rclcpp REQUIRED)

# 查找 Action 通信相关依赖
find_package(rclcpp_action REQUIRED)

# 查找机械臂控制消息相关依赖
find_package(control_msgs REQUIRED)

# 查找轨迹点消息相关依赖
find_package(trajectory_msgs REQUIRED)

# 查找吸盘控制服务相关依赖
find_package(std_srvs REQUIRED)

# 查找吸盘状态消息相关依赖
find_package(std_msgs REQUIRED)

# 将 arm_control.cpp 编译为名为 arm_control 的可执行文件
add_executable(arm_control src/arm_control.cpp)

# 为 arm_control 可执行文件配置编译和链接所需的依赖
ament_target_dependencies(arm_control
  rclcpp
  rclcpp_action
  control_msgs
  trajectory_msgs
  std_srvs
  std_msgs
)

# 将可执行文件安装到 ros2 run 查找的目录
install(
  TARGETS arm_control
  DESTINATION lib/${PROJECT_NAME}
)

# 安装下列目录后，control.launch.py 就能通过 FindPackageShare 找到这些资源。
install(
  DIRECTORY config launch urdf
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES
    README.md
    ../../LICENSE
    ../../NOTICE
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

# 模块作用总结
# 1. 声明这是一个 ament_cmake 类型的 ROS 2 包。
# 2. 编译并安装 arm_control，供 ros2 run training_control arm_control 启动。
# 3. install() 把这些资源安装到 share/training_control，供 ros2 launch 和 FindPackageShare 查找。
# 4. 同时安装 README、LICENSE 和 NOTICE，方便别人构建、运行和确认资源来源。
