cmake_minimum_required(VERSION 3.8)
project(robotic_arm_app)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ── Executable 1: robotic_arm_app ──────────────────────────────────────────
add_executable(robotic_arm_app src/moveit_interface.cpp)
ament_target_dependencies(robotic_arm_app
  rclcpp
  moveit_ros_planning_interface
)

# ── Executable 2: moveit_interface ────────────────────────────────────────
add_executable(moveit_interface src/moveit_interface.cpp)
ament_target_dependencies(moveit_interface
  rclcpp
  moveit_ros_planning_interface
  tf2
  tf2_geometry_msgs
)

install(TARGETS
  robotic_arm_app
  moveit_interface
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()