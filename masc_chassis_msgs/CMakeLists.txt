cmake_minimum_required(VERSION 3.8)
project(masc_chassis_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

set(msg_files
  "msg/BmsStatus.msg"
  "msg/CanFrameStats.msg"
  "msg/CanFrameStatsArray.msg"
  "msg/ChassisStatus.msg"
  "msg/CommStatus.msg"
  "msg/DriveMotor.msg"
  "msg/DriveMotorStatus.msg"
  "msg/ServoMotor.msg"
  "msg/ServoMotorStatus.msg"
)

set(srv_files
  "srv/CalibrateServoZero.srv"
  "srv/ClearFault.srv"
  "srv/SetMotionMode.srv"
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  DEPENDENCIES
    builtin_interfaces
    std_msgs
  ADD_LINTER_TESTS
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
