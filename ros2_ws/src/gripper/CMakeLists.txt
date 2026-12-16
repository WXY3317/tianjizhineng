cmake_minimum_required(VERSION 3.8)
project(gripper)
find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GripperCommand.msg" "msg/GripperState.msg" "msg/GripperAck.msg"
  DEPENDENCIES builtin_interfaces)
install(PROGRAMS sim_grippers DESTINATION lib/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
