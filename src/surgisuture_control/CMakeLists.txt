cmake_minimum_required(VERSION 3.16)
project(surgisuture_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(surgisuture_interfaces REQUIRED)

add_library(surgisuture_control_safety SHARED
  src/joint_safety_guard.cpp
)
target_include_directories(surgisuture_control_safety PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS surgisuture_control_safety
  EXPORT export_surgisuture_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(surgisuture_control_safety)
ament_export_targets(export_surgisuture_control)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_safety_guard test/test_joint_safety_guard.cpp)
  target_link_libraries(test_joint_safety_guard surgisuture_control_safety)
endif()

ament_package()
