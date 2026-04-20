cmake_minimum_required(VERSION 3.14)
project(formula_tron_telemetry_cpp LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

add_library(telemetry_packet STATIC
  src/telemetry_packet.cpp
)
target_include_directories(telemetry_packet PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(nav_msgs QUIET)
find_package(std_msgs QUIET)

if(ament_cmake_FOUND AND rclcpp_FOUND AND nav_msgs_FOUND AND std_msgs_FOUND)
  add_executable(telemetry_streamer_node
    src/telemetry_streamer_node.cpp
  )
  target_link_libraries(telemetry_streamer_node telemetry_packet)
  ament_target_dependencies(telemetry_streamer_node rclcpp nav_msgs std_msgs)

  install(TARGETS telemetry_packet telemetry_streamer_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
endif()

enable_testing()
add_executable(test_telemetry_packet test/test_telemetry_packet.cpp)
target_link_libraries(test_telemetry_packet PRIVATE telemetry_packet)
add_test(NAME test_telemetry_packet COMMAND test_telemetry_packet)

if(ament_cmake_FOUND)
  ament_package()
endif()
