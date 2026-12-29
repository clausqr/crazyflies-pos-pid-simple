cmake_minimum_required(VERSION 3.8)
project(crazyflies_pos_pid_simple)

find_package(ament_cmake REQUIRED)

install(PROGRAMS pos_pid.py start.sh DESTINATION lib/${PROJECT_NAME})

ament_package()
