cmake_minimum_required(VERSION 3.8)
project(rci_hqp_controller)

# ---- Compiler / build settings ----
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_definitions(-DEIGEN_RUNTIME_NO_MALLOC)

# (원하면 유지) -Ofast는 컴파일러/플랫폼에 따라 수치 안정성 영향 가능
add_compile_options(-Ofast)

# ---- ament ----
find_package(ament_cmake REQUIRED)

# ---- External libs ----
find_package(Boost REQUIRED COMPONENTS system)
find_package(pinocchio REQUIRED)
find_package(eiquadprog REQUIRED)
find_package(Eigen3 REQUIRED)

# ---- Headers / Sources ----
set(${PROJECT_NAME}_MATH_HEADERS
  include/rci_hqp_controller/math/util.hpp
  include/rci_hqp_controller/math/constraint_equality.hpp
  include/rci_hqp_controller/math/constraint_inequality.hpp
)

set(${PROJECT_NAME}_TASKS_HEADERS
  include/rci_hqp_controller/tasks/task_joint_bound.hpp
  include/rci_hqp_controller/tasks/task_joint_posture.hpp
  include/rci_hqp_controller/tasks/task_se3_goal.hpp
  include/rci_hqp_controller/tasks/task_avoid_singularity.hpp
)

set(${PROJECT_NAME}_TRAJECTORIES_HEADERS
  include/rci_hqp_controller/trajectory/trajectory_base.hpp
  include/rci_hqp_controller/trajectory/trajectory_posture.hpp
  include/rci_hqp_controller/trajectory/trajectory_se3.hpp
)

set(${PROJECT_NAME}_SOLVERS_HEADERS
  include/rci_hqp_controller/solver/hqp_solver.hpp
)

set(${PROJECT_NAME}_ROBOTS_HEADERS
  include/rci_hqp_controller/robot/robot_wrapper.hpp
)

set(${PROJECT_NAME}_HEADERS
  ${${PROJECT_NAME}_MATH_HEADERS}
  ${${PROJECT_NAME}_TASKS_HEADERS}
  ${${PROJECT_NAME}_TRAJECTORIES_HEADERS}
  ${${PROJECT_NAME}_SOLVERS_HEADERS}
  ${${PROJECT_NAME}_ROBOTS_HEADERS}
)

set(${PROJECT_NAME}_MATH_SOURCES
  src/math/util.cpp
)

set(${PROJECT_NAME}_TASK_SOURCES
  src/tasks/task_joint_bound.cpp
  src/tasks/task_joint_posture.cpp
  src/tasks/task_se3_goal.cpp
  src/tasks/task_avoid_singularity.cpp
)

set(${PROJECT_NAME}_TRAJECTORIES_SOURCES
  src/trajectory/trajectory_posture.cpp
  src/trajectory/trajectory_se3.cpp
)

set(${PROJECT_NAME}_SOLVERS_SOURCES
  src/solver/hqp_solver.cpp
)

set(${PROJECT_NAME}_ROBOTS_SOURCES
  src/robot/robot_wrapper.cpp
)

set(${PROJECT_NAME}_SOURCES
  ${${PROJECT_NAME}_MATH_SOURCES}
  ${${PROJECT_NAME}_TASK_SOURCES}
  ${${PROJECT_NAME}_TRAJECTORIES_SOURCES}
  ${${PROJECT_NAME}_SOLVERS_SOURCES}
  ${${PROJECT_NAME}_ROBOTS_SOURCES}
)

# ---- Library ----
add_library(${PROJECT_NAME} SHARED
  ${${PROJECT_NAME}_SOURCES}
  ${${PROJECT_NAME}_HEADERS}
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ament_target_dependencies는 ROS 패키지들에 주로 씀.
# 여기서는 외부 라이브러리이므로 target_link_libraries로 연결.
target_link_libraries(${PROJECT_NAME}
  eiquadprog::eiquadprog
  pinocchio::pinocchio
  Boost::system
  Eigen3::Eigen
)

# ---- Install ----
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# ---- Export ----
ament_export_include_directories(include)

# 외부 의존도 export (다른 패키지가 find_package로 가져갈 때 도움)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Boost pinocchio eiquadprog Eigen3)
ament_export_libraries(${PROJECT_NAME})

ament_package()
