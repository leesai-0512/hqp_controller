cmake_minimum_required(VERSION 3.8)
project(rci_action_manager)

# ---- Compiler settings ----
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

add_definitions(-DEIGEN_RUNTIME_NO_MALLOC)

# ---- ROS2 packages ----
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED) # 추가

find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

find_package(rosidl_default_generators REQUIRED)
# find_package(rosidl_generator_cpp REQUIRED)
# ---- External libs ----
find_package(Boost REQUIRED COMPONENTS system)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(eiquadprog REQUIRED)
find_package(rci_hqp_controller REQUIRED)
find_package(rci_interfaces REQUIRED)


# ---- Library (same idea as ROS1 SHARED lib) ----
set(${PROJECT_NAME}_HEADERS
  include/rci_action_manager/controller/controller.hpp
  include/rci_action_manager/simulation/simulation.hpp
  include/rci_action_manager/servers/jointposture_server.hpp
  include/rci_action_manager/servers/se3_server.hpp
  include/rci_action_manager/servers/action_server_base.hpp
)

set(${PROJECT_NAME}_SOURCES
  src/controller/controller.cpp
  src/servers/se3_server.cpp
  src/servers/jointposture_server.cpp
)

add_library(${PROJECT_NAME}_lib SHARED
  ${${PROJECT_NAME}_SOURCES}
  ${${PROJECT_NAME}_HEADERS}
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  rclcpp_action
  std_msgs
  sensor_msgs
  geometry_msgs
  rci_hqp_controller
  rci_interfaces
)

target_link_libraries(${PROJECT_NAME}_lib

  pinocchio::pinocchio
  eiquadprog::eiquadprog
  Boost::system
  Eigen3::Eigen
  pthread
)

# ---- Executable (simulation) ----
add_executable(${PROJECT_NAME}_simulation src/simulation/simulation.cpp)
ament_target_dependencies(${PROJECT_NAME}_simulation rclcpp)
target_link_libraries(${PROJECT_NAME}_simulation ${PROJECT_NAME}_lib)

# ---- Install ----
install(TARGETS
  ${PROJECT_NAME}_lib
  ${PROJECT_NAME}_simulation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY script
  DESTINATION share/${PROJECT_NAME}
)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)

ament_package()
