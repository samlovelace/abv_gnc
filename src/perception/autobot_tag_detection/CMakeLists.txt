cmake_minimum_required(VERSION 3.8)
project(autobot_tag_detection)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(autobot_common REQUIRED)
find_package(autobot_config REQUIRED)
find_package(autobot_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Modern cv::aruco::CharucoDetector/CharucoBoard (objdetect module) needs
# OpenCV >= 4.7 for configurable ChArUco boards - the /usr/local build
# (confirmed 4.7.0) has it, the system package (4.5.4) does not. Same pin
# iris_aruco_detector's CMakeLists uses.
#
# Deliberately NOT depending on cv_bridge here: ROS Humble's cv_bridge is
# built against the system OpenCV (4.5.x), so linking it into a binary that
# also links /usr/local's 4.7.0 build loads two different libopencv_core
# ABIs into the same process at once (confirmed via ldd - both
# libopencv_core.so.407 and .so.4.5d present), which is exactly the kind of
# thing that can silently corrupt cv::Mat reference counting at runtime.
# Image decoding is done manually instead (see TagDetectionHandler::onImage),
# matching autobot_obj_detection's existing bgr8/rgb8 pattern - cv_bridge
# was never required for that, just convenient.
set(OpenCV_DIR "/usr/local/lib/cmake/opencv4")
find_package(OpenCV REQUIRED)

add_executable(${PROJECT_NAME}
  src/main.cpp
  src/TagDetectionHandler.cpp
  src/MarkerBoardDetector.cpp
  src/CharucoBoardDetector.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  autobot_common::autobot_common
  autobot_config::percep_config
  ${OpenCV_LIBS}
  yaml-cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  sensor_msgs
  geometry_msgs
  tf2_ros
  autobot_msgs
  Eigen3
)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
