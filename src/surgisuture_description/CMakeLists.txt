cmake_minimum_required(VERSION 3.16)
project(surgisuture_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/joint_state_gui.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
