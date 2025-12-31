cmake_minimum_required(VERSION 3.8)
project(pgm_map_creator_ignition)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ===== FIND DEPENDENCIES =====
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ignition-gazebo6 REQUIRED)
find_package(ignition-common4 REQUIRED)
find_package(ignition-msgs8 REQUIRED)
find_package(ignition-plugin1 REQUIRED)
find_package(sdformat12 REQUIRED)

# ===== INCLUDE DIRECTORIES =====
include_directories(include)

# ===== IGNITION GAZEBO PLUGIN (untuk integrasi dengan Gazebo) =====
add_library(pgm_map_creator_plugin SHARED
  src/pgm_map_creator_plugin.cpp
)
target_link_libraries(pgm_map_creator_plugin
  ignition-gazebo6::ignition-gazebo6
  ignition-common4::ignition-common4
  ignition-plugin1::ignition-plugin1
  sdformat12::sdformat12
)

# ===== CREATE EXECUTABLE (NODE) =====
add_executable(pgm_map_creator_node 
  src/pgm_map_creator_node.cpp
)
ament_target_dependencies(pgm_map_creator_node
  rclcpp
)
# Link Ignition libraries
target_link_libraries(pgm_map_creator_node
  ignition-gazebo6::ignition-gazebo6
  ignition-common4::ignition-common4
  ignition-msgs8::ignition-msgs8
)

# ===== INSTALL EXECUTABLES =====
install(TARGETS
  pgm_map_creator_node
  DESTINATION lib/${PROJECT_NAME}
)

# ===== INSTALL PLUGIN =====
install(TARGETS
  pgm_map_creator_plugin
  DESTINATION lib/${PROJECT_NAME}
)

# ===== INSTALL DIRECTORIES (launch, config, worlds, dll) =====
install(DIRECTORY
  launch
  worlds
  DESTINATION share/${PROJECT_NAME}
)

# ===== TESTING =====
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()