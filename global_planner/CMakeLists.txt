cmake_minimum_required(VERSION 3.8)
project(global_planner)

# 지정이 없으면 Release로 빌드한다. colcon 기본값은 빈 문자열이라 A* 탐색과
# inflation이 -O0으로 빌드된다. RelWithDebInfo 등은 --cmake-args로 덮어쓴다.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(standalone_global_planner src/standalone_global_planner.cpp)
target_include_directories(standalone_global_planner PRIVATE include)

ament_target_dependencies(
  standalone_global_planner
  geometry_msgs
  nav_msgs
  rclcpp
)

install(
  TARGETS standalone_global_planner
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
