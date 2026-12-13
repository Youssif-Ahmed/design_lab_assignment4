cmake_minimum_required(VERSION 3.8)
project(lab4_detection)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BBox.msg"
  "msg/BBoxArray.msg"
  DEPENDENCIES geometry_msgs std_msgs
)

# Python module is named lab4_nodes (must differ from the interface package name)
ament_python_install_package(lab4_nodes)

install(PROGRAMS
  scripts/image_publisher
  scripts/detector
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
