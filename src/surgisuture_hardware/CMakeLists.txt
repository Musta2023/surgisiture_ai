cmake_minimum_required(VERSION 3.16)
project(surgisuture_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(surgisuture_interfaces REQUIRED)

add_library(surgisuture_hardware_protocol SHARED
  src/crc16.cpp
  src/posix_serial_transport.cpp
  src/protocol_codec.cpp
)
target_include_directories(surgisuture_hardware_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(esp32_comm_test_bridge
  src/esp32_comm_test_bridge.cpp
)
target_link_libraries(esp32_comm_test_bridge
  surgisuture_hardware_protocol
)
ament_target_dependencies(esp32_comm_test_bridge
  rclcpp
  std_msgs
  surgisuture_interfaces
)

add_executable(esp32_master_bridge
  src/esp32_master_bridge.cpp
)
target_link_libraries(esp32_master_bridge
  surgisuture_hardware_protocol
)
ament_target_dependencies(esp32_master_bridge
  rclcpp
  std_msgs
  surgisuture_interfaces
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS surgisuture_hardware_protocol
  EXPORT export_surgisuture_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS esp32_comm_test_bridge esp32_master_bridge
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(surgisuture_hardware_protocol)
ament_export_targets(export_surgisuture_hardware)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_transport_crc test/test_transport_crc.cpp)
  target_link_libraries(test_transport_crc surgisuture_hardware_protocol)

  ament_add_gtest(test_protocol_codec test/test_protocol_codec.cpp)
  target_link_libraries(test_protocol_codec surgisuture_hardware_protocol)
endif()

ament_package()
