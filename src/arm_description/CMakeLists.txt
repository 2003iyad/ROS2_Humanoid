cmake_minimum_required(VERSION 3.8)
project(arm_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes launch rviz
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/table_grid.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
