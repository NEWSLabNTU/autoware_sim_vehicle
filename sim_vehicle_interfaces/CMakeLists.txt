cmake_minimum_required(VERSION 3.10)
project(sim_vehicle_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Fault.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
