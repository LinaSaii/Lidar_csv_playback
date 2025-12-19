cmake_minimum_required(VERSION 3.5)
project(lidar_csv_playback)

# Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# Publisher node
add_executable(lidar_csv_publisher src/lidar_csv_publisher.cpp)
ament_target_dependencies(lidar_csv_publisher rclcpp sensor_msgs)

# Subscriber node
add_executable(lidar_subscriber src/lidar_subscriber.cpp)
ament_target_dependencies(lidar_subscriber rclcpp sensor_msgs)

# Install executables
install(TARGETS
  lidar_csv_publisher
  lidar_subscriber
  DESTINATION lib/${PROJECT_NAME}
)
# Install config files
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
