cmake_minimum_required(VERSION 3.8)
project(tf_homework)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)

# 类声明（.hpp）统一放在 include/tf_homework/ 下
set(TF_HOMEWORK_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)

# ---------------- 题目 1：静态广播 ----------------
add_executable(static_tf_broadcaster src/static_tf_broadcaster.cpp)
target_include_directories(static_tf_broadcaster PRIVATE ${TF_HOMEWORK_INCLUDE_DIR})
ament_target_dependencies(static_tf_broadcaster
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
)

# ---------------- 题目 2：动态广播 ----------------
add_executable(dynamic_tf_broadcaster src/dynamic_tf_broadcaster.cpp)
target_include_directories(dynamic_tf_broadcaster PRIVATE ${TF_HOMEWORK_INCLUDE_DIR})
ament_target_dependencies(dynamic_tf_broadcaster
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
  turtlesim
)

# ---------------- 题目 3：监听器 ----------------
add_executable(tf_listener src/tf_listener.cpp)
target_include_directories(tf_listener PRIVATE ${TF_HOMEWORK_INCLUDE_DIR})
ament_target_dependencies(tf_listener
  rclcpp
  tf2
  tf2_ros
  geometry_msgs
)

install(TARGETS
  static_tf_broadcaster
  dynamic_tf_broadcaster
  tf_listener
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
