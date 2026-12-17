cmake_minimum_required(VERSION 3.8)
project(autobot_calibration)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(autobot_common REQUIRED)
find_package(autobot_config REQUIRED)
find_package(autobot_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Only needs calib3d's cv::calibrateHandEye - no cv_bridge, no aruco/objdetect,
# so (unlike autobot_tag_detection) there's no ABI-conflict reason to pin to
# the /usr/local 4.7.0 build; the system OpenCV package is fine here.
find_package(OpenCV REQUIRED COMPONENTS core calib3d)

add_executable(${PROJECT_NAME}
  src/main.cpp
  src/CalibrationHandler.cpp
  src/HandEyeCalibrationStateMachine.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
  ${CMAKE_CURRENT_LIST_DIR}/include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}
  autobot_common::autobot_common
  autobot_config::manip_config
  autobot_config::percep_config
  ${OpenCV_LIBS}
  yaml-cpp
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_action
  sensor_msgs
  geometry_msgs
  tf2_ros
  autobot_msgs
  Eigen3
)

install(TARGETS ${PROJECT_NAME}
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
