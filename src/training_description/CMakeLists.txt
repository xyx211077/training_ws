cmake_minimum_required(VERSION 3.16)
project(training_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
ament_package()

# 模块作用总结
# 这个包不编译 C++ 程序，只把 urdf 目录安装到 share/training_description，
# 供 xacro、sim.launch.py 和 training_control 的模型入口查找。
