cmake_minimum_required(VERSION 3.8)
project(crazyflies_swarm_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(tf2 REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(visualization_msgs REQUIRED)

# Include directories
include_directories(include)

# Testing dependencies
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

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PerceptiveField.msg"
  DEPENDENCIES std_msgs nav_msgs geometry_msgs
)

# Export dependencies
ament_export_dependencies(rosidl_default_runtime)

# Create Cpp executable
add_executable(perceptive_field_node src/perceptive_field_node.cpp)
ament_target_dependencies(perceptive_field_node rclcpp nav_msgs geometry_msgs tf2 visualization_msgs)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp)

target_link_libraries(perceptive_field_node "${cpp_typesupport_target}")


# Install cpp executable
install(TARGETS
  perceptive_field_node
  DESTINATION lib/${PROJECT_NAME})

# Install Python modules
ament_python_install_package(${PROJECT_NAME}_python)
# Install Python executables
install(PROGRAMS
  scripts/crazyflies_ros_wrapper.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/goal_vis.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/params_server.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
