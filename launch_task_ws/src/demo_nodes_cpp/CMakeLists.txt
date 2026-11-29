cmake_minimum_required(VERSION 3.8)
project(demo_nodes_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(talker src/talker.cpp)
target_compile_features(talker PUBLIC cxx_std_17)
ament_target_dependencies(talker rclcpp std_msgs)

add_executable(listener src/listener.cpp)
target_compile_features(listener PUBLIC cxx_std_17)
ament_target_dependencies(listener rclcpp std_msgs)

install(TARGETS talker listener
  DESTINATION lib/${PROJECT_NAME})

ament_package()
