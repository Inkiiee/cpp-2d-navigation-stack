cmake_minimum_required(VERSION 3.8)
project(cpp_2d_slam)

# colcon은 기본 빌드 타입을 지정하지 않으므로 그냥 빌드하면 최적화가 꺼진 채(-O0)
# 만들어진다. 스캔 매칭(NDT/CSM/KD-tree)이 수 배 느려져 실시간성에 직접 영향을 주므로
# 명시적인 지정이 없을 때만 Release를 기본값으로 둔다.
# 디버그 심볼이 필요하면 --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo 로 덮어쓴다.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(
  include
  include/${PROJECT_NAME}
  include/slam
  include/slam/base
)

# find ROS dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# find Qt dependencies
find_package(Qt6 REQUIRED COMPONENTS Gui Core Widgets)

# CI의 g2o 잡이 켠다. g2o를 못 찾으면 내장 최적화기로 조용히 넘어가지 않고 구성 단계에서 실패한다.
option(CPP_2D_SLAM_REQUIRE_G2O "Fail if g2o is not found" OFF)
find_path(G2O_INCLUDE_DIR NAMES g2o/core/sparse_optimizer.h)
find_library(G2O_CORE_LIBRARY NAMES g2o_core)
find_library(G2O_STUFF_LIBRARY NAMES g2o_stuff)
find_library(G2O_TYPES_SLAM2D_LIBRARY NAMES g2o_types_slam2d)
find_library(G2O_SOLVER_EIGEN_LIBRARY NAMES g2o_solver_eigen)

set(ROS_DEPEND
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
)

set(QtLib
  Qt6::Core
  Qt6::Gui
  Qt6::Widgets
  Eigen3::Eigen
)

# src/cpp_2d_slam/teleopt.cpp(키보드 텔레옵 실험 코드)는 쓰지 않아 빌드하지 않는다.
set(SLAM_CORE_SOURCES
  src/painter.cpp
  src/bridge.cpp
  src/slam/base/scan_match.cpp
  src/slam/base/slam_basic.cpp
  src/slam/base/my_pose_graph.cpp
  src/slam/base/map_backend.cpp
  src/slam/scan_relocalizer.cpp
  src/slam/scan_match_backend.cpp
  src/slam/loop_detecter.cpp
  src/slam/slam.cpp
  include/painter.h
  include/bridge.h
  include/slam/scan_match_backend.h
  include/slam/loop_detecter.h
  include/slam/slam.h
)

set(APP_SOURCES
  src/main.cpp
  src/${PROJECT_NAME}/imu_receive_node.cpp
  src/${PROJECT_NAME}/sensor_receive_node.cpp
  src/${PROJECT_NAME}/odom_receive_node.cpp
  src/${PROJECT_NAME}/plan_receive_node.cpp
)

add_library(${PROJECT_NAME}_core STATIC
  ${SLAM_CORE_SOURCES}
)

ament_target_dependencies(${PROJECT_NAME}_core
  ${ROS_DEPEND}
)

target_link_libraries(${PROJECT_NAME}_core ${QtLib})

add_executable(${PROJECT_NAME}
  ${APP_SOURCES}
)

set_target_properties(${PROJECT_NAME} PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
)

ament_target_dependencies(${PROJECT_NAME}
  ${ROS_DEPEND}
)

target_link_libraries(${PROJECT_NAME} ${PROJECT_NAME}_core)

if(G2O_INCLUDE_DIR AND G2O_CORE_LIBRARY AND G2O_STUFF_LIBRARY AND G2O_TYPES_SLAM2D_LIBRARY AND G2O_SOLVER_EIGEN_LIBRARY)
  target_include_directories(${PROJECT_NAME}_core PRIVATE ${G2O_INCLUDE_DIR})
  target_compile_definitions(${PROJECT_NAME}_core PRIVATE CPP_2D_SLAM_HAS_G2O=1)
  target_link_libraries(${PROJECT_NAME}_core
    ${G2O_CORE_LIBRARY}
    ${G2O_STUFF_LIBRARY}
    ${G2O_TYPES_SLAM2D_LIBRARY}
    ${G2O_SOLVER_EIGEN_LIBRARY}
  )
  # 소스로 설치한 g2o(G2O_HAVE_LOGGING)는 헤더 안에서 spdlog/fmt를 쓴다.
  # g2o를 파일 경로로만 링크하면 fmt가 링크 줄에 빠져 "DSO missing from command line" 에러가 난다.
  find_package(spdlog QUIET)
  find_package(fmt QUIET)
  if(spdlog_FOUND)
    target_link_libraries(${PROJECT_NAME}_core spdlog::spdlog)
  endif()
  if(fmt_FOUND)
    target_link_libraries(${PROJECT_NAME}_core fmt::fmt)
  endif()
  message(STATUS "g2o found: enabling g2o pose graph optimization with Huber kernel on loop edges")
else()
  if(CPP_2D_SLAM_REQUIRE_G2O)
    message(FATAL_ERROR "CPP_2D_SLAM_REQUIRE_G2O is ON but g2o was not found")
  endif()
  message(STATUS "g2o not found: using built-in pose graph optimizer")
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_cpp_2d_slam
    test/test_pose_graph.cpp
    test/test_scan_match_fusion.cpp
    test/test_scan_relocalizer.cpp
    test/test_slam_threads.cpp
    test/test_latest_scan_mailbox.cpp
    test/test_gyro_yaw_fusion.cpp
    test/test_deskew_extrapolation.cpp
    test/test_loop_correction.cpp
    test/test_scan_extrinsic.cpp
    test/test_occupancy_rebuild.cpp
    test/test_scan_time_alignment.cpp
    test/test_map_scalability.cpp
  )
  target_link_libraries(test_cpp_2d_slam ${PROJECT_NAME}_core)
  set_tests_properties(test_cpp_2d_slam PROPERTIES
    ENVIRONMENT "QT_QPA_PLATFORM=offscreen"
  )
endif()

install(
  TARGETS
    ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
