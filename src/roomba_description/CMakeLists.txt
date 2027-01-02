cmake_minimum_required(VERSION 3.8)
project(roomba_description)

find_package(ament_cmake REQUIRED)

# Copy the urdf folder to where ROS 2 can find it
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})

ament_package()
