cmake_minimum_required(VERSION 3.16)
project(training_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(training_suction_system SHARED src/suction_system.cpp)
target_compile_features(training_suction_system PRIVATE cxx_std_17)
target_link_libraries(training_suction_system gz-sim::gz-sim gz-plugin::register)
ament_target_dependencies(training_suction_system rclcpp std_msgs std_srvs)

install(TARGETS training_suction_system LIBRARY DESTINATION lib)
install(DIRECTORY config assets DESTINATION share/${PROJECT_NAME})
ament_python_install_package(${PROJECT_NAME})
ament_package()

# 模块作用总结
# 1. 编译 suction_system.cpp 为 Gazebo 可加载的共享库 training_suction_system。
# 2. 链接 Gazebo Sim、Gazebo Plugin 和 rclcpp 等依赖。
# 3. 安装场地配置、标签图片、Python 场地生成模块以及插件库。
# 4. sim.launch.py 通过这个包找到生成场地所需的 field.yaml 和 Gazebo 插件。
