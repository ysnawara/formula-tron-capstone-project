cmake_minimum_required(VERSION 3.5)
project(f1tenth_gazebo_sim)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
# Only need ament_cmake for this package since we're just installing files
# Runtime dependencies are handled by package.xml
find_package(ament_cmake REQUIRED)

# Install python scripts
install(PROGRAMS
  f1tenth_gazebo_sim/vision_pid_node.py
  f1tenth_gazebo_sim/ackermann_to_twist.py
  f1tenth_gazebo_sim/camera_republish_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

# Install URDF files
install(DIRECTORY
  urdf
  DESTINATION share/${PROJECT_NAME}
)

# Install world files
install(DIRECTORY
  worlds
  DESTINATION share/${PROJECT_NAME}
)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

