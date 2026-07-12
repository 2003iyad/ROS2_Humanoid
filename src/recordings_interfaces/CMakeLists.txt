cmake_minimum_required(VERSION 3.8)
project(recordings_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/StartRecording.srv"
  "srv/PlayRecording.srv"
  "srv/DeleteRecording.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
