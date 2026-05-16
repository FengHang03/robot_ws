cmake_minimum_required(VERSION 3.8)
project(arm_control_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(motion_controller_node
  src/motion_controller_node.cpp
)

ament_target_dependencies(motion_controller_node
  rclcpp
)

add_executable(puma560_demo
  src/robot_model/puma560_demo.cpp
  src/robot_model/robot_model.cpp
  src/robot_model/dh_transform.cpp
  src/robot_model/ik_solver.cpp
  src/robot_model/trajectory_generator.cpp
)

target_include_directories(puma560_demo PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src/robot_model
)

target_link_libraries(puma560_demo
  Eigen3::Eigen
)

install(TARGETS
  motion_controller_node
  puma560_demo
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()