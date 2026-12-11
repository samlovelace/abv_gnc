cmake_minimum_required(VERSION 3.8)
project(autobot_manip_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(autobot_common REQUIRED)
find_package(autobot_manip_common REQUIRED)
find_package(autobot_msgs REQUIRED)
find_package(ptera_msgs REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(plog REQUIRED)

# Dynamixel SDK and the Rebot motorbridge ABI are each optional: neither is
# required to build this package, only to build the backend that uses it.
# A machine without one (or either) installed still builds everything else.

find_library(DYNAMIXEL_LIB dxl_x64_cpp PATHS /usr/local/lib)
find_path(DYNAMIXEL_INCLUDE_DIR dynamixel_sdk/dynamixel_sdk.h PATHS /usr/local/include)
if(DYNAMIXEL_LIB AND DYNAMIXEL_INCLUDE_DIR)
    set(HAVE_DYNAMIXEL TRUE)
    message(STATUS "Found Dynamixel SDK: ${DYNAMIXEL_LIB} -- building DynamixelManipComms")
else()
    message(STATUS "Dynamixel SDK not found -- DynamixelManipComms will not be built")
endif()

if(NOT DEFINED MOTOR_ABI_LIB)
    # Locate the motorbridge pip package's bundled libmotor_abi.so
    find_package(Python3 COMPONENTS Interpreter QUIET)
    if(Python3_Interpreter_FOUND)
        execute_process(
            COMMAND ${Python3_EXECUTABLE} -c
                    "import motorbridge, os; print(os.path.join(os.path.dirname(motorbridge.__file__), 'lib', 'libmotor_abi.so'))"
            OUTPUT_VARIABLE MOTOR_ABI_LIB
            OUTPUT_STRIP_TRAILING_WHITESPACE
            RESULT_VARIABLE MOTOR_ABI_LIB_RESULT
            ERROR_QUIET
        )
    endif()
endif()
if(MOTOR_ABI_LIB AND EXISTS "${MOTOR_ABI_LIB}")
    set(HAVE_REBOT TRUE)
    message(STATUS "Found motorbridge ABI library: ${MOTOR_ABI_LIB} -- building RebotManipComms")
else()
    message(STATUS "motorbridge pip package not found -- RebotManipComms will not be built "
                    "(install it with 'pip3 install --user motorbridge' to enable)")
endif()

set(SOURCES
    src/RosManipComms.cpp
    src/HardwareManager.cpp
    src/main.cpp
    src/ManipulatorFactory.cpp
)

if(HAVE_DYNAMIXEL)
    list(APPEND SOURCES src/DynamixelManipComms.cpp)
endif()

if(HAVE_REBOT)
    list(APPEND SOURCES src/motorbridge/motor_bridge.cpp src/RebotManipComms.cpp)
endif()

add_executable(${PROJECT_NAME} ${SOURCES})

target_include_directories(${PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    $<$<BOOL:${HAVE_DYNAMIXEL}>:HAVE_DYNAMIXEL>
    $<$<BOOL:${HAVE_REBOT}>:HAVE_REBOT>
)

if(HAVE_DYNAMIXEL)
    target_include_directories(${PROJECT_NAME} PRIVATE ${DYNAMIXEL_INCLUDE_DIR})
endif()

if(HAVE_REBOT)
    target_include_directories(${PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/include/autobot_manip_hardware/motorbridge)
endif()

ament_target_dependencies(${PROJECT_NAME}
    rclcpp
    std_msgs
    sensor_msgs
    autobot_common
    autobot_manip_common
    autobot_msgs
    ptera_msgs
    Eigen3
    kdl_parser
)

target_link_libraries(${PROJECT_NAME} plog::plog)

if(HAVE_DYNAMIXEL)
    target_link_libraries(${PROJECT_NAME} ${DYNAMIXEL_LIB})
endif()

if(HAVE_REBOT)
    target_link_libraries(${PROJECT_NAME} ${MOTOR_ABI_LIB})
endif()

# Standalone 6-DOF mobile base simulator (publishes robot/state)
add_executable(base_sim src/BaseSimNode.cpp)

target_include_directories(base_sim PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/include
)

ament_target_dependencies(base_sim
    rclcpp
    sensor_msgs
    geometry_msgs
    autobot_common
    autobot_manip_common
    ptera_msgs
)

install(TARGETS ${PROJECT_NAME} base_sim DESTINATION lib/${PROJECT_NAME})

ament_package()
