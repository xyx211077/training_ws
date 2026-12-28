cmake_minimum_required(VERSION 3.16)
project(training_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()

# 模块作用总结
# 这个包只安装 launch 目录，提供考核方的基础 Gazebo 场地启动入口。
# sim.launch.py 会进一步调用 training_description 和 training_sim 中的资源。
