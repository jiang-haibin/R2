cmake_minimum_required(VERSION 3.8)
project(r2_start)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config monitor web DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/r2_monitor.py DESTINATION lib/${PROJECT_NAME} RENAME monitor)
ament_package()
