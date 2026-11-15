cmake_minimum_required(VERSION 3.16)
project(carehome_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/DeliveryRequest.msg"
  "msg/BlockageObservation.msg"
  "msg/DeliveryStatus.msg"
  "msg/DecisionEvent.msg"
  "msg/MissionReadiness.msg"
  "msg/NavigationOwnership.msg"
  "srv/SetDeliveryReadiness.srv"
  DEPENDENCIES builtin_interfaces
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
