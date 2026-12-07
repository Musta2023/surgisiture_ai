cmake_minimum_required(VERSION 3.16)
project(surgisuture_simulation)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(surgisuture_silicone_tissue_support SHARED
  plugins/silicone_tissue_support_system.cpp
)
target_compile_features(surgisuture_silicone_tissue_support PUBLIC cxx_std_17)
target_link_libraries(surgisuture_silicone_tissue_support
  gz-sim8::gz-sim8
  gz-transport13::gz-transport13
)

install(TARGETS surgisuture_silicone_tissue_support
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY worlds models config launch fem sofa
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY surgisuture_simulation/
  DESTINATION share/${PROJECT_NAME}/python
)

install(PROGRAMS
  scripts/robot_spawner.py
  scripts/silicone_model_spawner.py
  scripts/needle_spawner.py
  scripts/suture_target_publisher.py
  scripts/needle_attachment_manager.py
  scripts/contact_monitor.py
  scripts/silicone_fem_cosim_node.py
  scripts/suturing_mission_controller.py
  scripts/workstation_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
