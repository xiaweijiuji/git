cmake_minimum_required(VERSION 3.8)
project(demo_bringup)

# 纯 launch 包：不含任何节点代码，只把 launch/ 目录安装到 share/demo_bringup 下。
find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
