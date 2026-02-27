cmake_minimum_required(VERSION 3.8)
project(lingao_gnss_msgs)

set(LINGAO_GNSS_MSG_FILES
  BestExtendedSolutionStatus.msg
  BESTNAV.msg
  BESTPOS.msg
  GnssHeader.msg
  HEADING.msg
  PositionOrVelocityType.msg
  SolutionSource.msg
  SolutionStatus.msg
)

set(LINGAO_GNSS_MSG_FILES_ROS2
  "msg/BestExtendedSolutionStatus.msg"
  "msg/BESTNAV.msg"
  "msg/BESTPOS.msg"
  "msg/GnssHeader.msg"
  "msg/HEADING.msg"
  "msg/PositionOrVelocityType.msg"
  "msg/SolutionSource.msg"
  "msg/SolutionStatus.msg"
)

if(DEFINED ENV{ROS_VERSION} AND "$ENV{ROS_VERSION}" STREQUAL "1")
  find_package(catkin REQUIRED COMPONENTS
    message_generation
    std_msgs
  )

  add_message_files(FILES ${LINGAO_GNSS_MSG_FILES})

  generate_messages(DEPENDENCIES std_msgs)

  catkin_package(
    CATKIN_DEPENDS
      message_runtime
      std_msgs
  )
else()
  find_package(ament_cmake REQUIRED)
  find_package(builtin_interfaces REQUIRED)
  find_package(rosidl_default_generators REQUIRED)
  find_package(std_msgs REQUIRED)

  rosidl_generate_interfaces(${PROJECT_NAME}
    ${LINGAO_GNSS_MSG_FILES_ROS2}
    DEPENDENCIES
      builtin_interfaces
      std_msgs
  )

  ament_export_dependencies(rosidl_default_runtime)
  ament_package()
endif()
