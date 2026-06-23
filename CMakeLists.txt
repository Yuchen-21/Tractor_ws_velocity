cmake_minimum_required(VERSION 3.0.2)
project(tractor_velocity_controller)

add_compile_options(-Wall -Wextra -Wpedantic)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  std_msgs
  tractor_can_adapter
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs roscpp std_msgs tractor_can_adapter
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(tractor_velocity_controller_node
  src/tractor_velocity_controller_node.cpp
)
target_link_libraries(tractor_velocity_controller_node
  ${catkin_LIBRARIES}
)
add_dependencies(tractor_velocity_controller_node
  ${catkin_EXPORTED_TARGETS}
)

install(TARGETS tractor_velocity_controller_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config scripts
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  USE_SOURCE_PERMISSIONS
)
