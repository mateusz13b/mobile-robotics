cmake_minimum_required(VERSION 3.8)
project(cleaner_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Waste.msg"
  "msg/WasteArray.msg"
  "msg/RobotStatus.msg"
  "msg/Inventory.msg"
  "msg/MissionStatus.msg"
  "srv/SetMode.srv"
  "srv/CollectWaste.srv"
  "srv/Unload.srv"
  "action/NavigateToPose.action"
  DEPENDENCIES geometry_msgs std_msgs action_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
