cmake_minimum_required(VERSION 3.8)
project(arduino_serial_bridge)

find_package(ament_cmake REQUIRED)
find_package(rclpy REQUIRED)

install(PROGRAMS
  src/arduino_serial_bridge_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arduino_serial_bridge_node
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
