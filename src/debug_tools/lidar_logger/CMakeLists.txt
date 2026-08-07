cmake_minimum_required(VERSION 3.8)
project(lidar_logger)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)


add_executable(lidar_logger_node src/lidar_logger_node.cpp)
ament_target_dependencies(lidar_logger_node
  rclcpp
  std_msgs
  sensor_msgs
)
add_executable(csv_to_rviz_node src/csv_to_rviz_node.cpp)
ament_target_dependencies(csv_to_rviz_node
  rclcpp
  std_msgs
  sensor_msgs
)
install(TARGETS
  lidar_logger_node
  csv_to_rviz_node
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
