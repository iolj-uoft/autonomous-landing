cmake_minimum_required(VERSION 3.10)
project(autonomous_landing)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(X11 REQUIRED)

# Landing math: PID, attitude buffer + derotation, pad Kalman filter, landing controller.
# Pure C++/Eigen, no ROS dependency (unit-tested in test/).
add_library(landing_core
  src/velocity_pid.cpp
  src/time_sync.cpp
  src/pad_kalman_filter.cpp
  src/pad_landing_controller.cpp
  src/patrol.cpp
  src/landing_reference.cpp
  src/robust_controller.cpp
  src/deck_motion.cpp)
target_include_directories(landing_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(landing_core PUBLIC cxx_std_17)
target_link_libraries(landing_core PUBLIC Eigen3::Eigen)

# Offboard mission node: state machine + PX4 I/O + pad tracking
add_executable(velocity_setpoint_control
  src/main.cpp
  src/velocity_setpoint_control.cpp
  src/px4_interface.cpp
  src/pad_tracker.cpp)
target_compile_features(velocity_setpoint_control PUBLIC cxx_std_17)
target_link_libraries(velocity_setpoint_control landing_core)
ament_target_dependencies(
  velocity_setpoint_control
  "rclcpp"
  "px4_msgs"
  "geometry_msgs"
  "tf2_msgs"
  )

# Re-stamps CameraInfo to match each Image (fixes "not synchronized" in apriltag_ros)
add_executable(camera_info_sync src/camera_info_sync.cpp)
target_compile_features(camera_info_sync PUBLIC cxx_std_17)
ament_target_dependencies(camera_info_sync "rclcpp" "sensor_msgs")

# Keyboard teleop (reads global key state through X11)
add_executable(keyboard_teleop src/keyboard_teleop.cpp)
target_compile_features(keyboard_teleop PUBLIC cxx_std_17)
target_link_libraries(keyboard_teleop X11::X11)
ament_target_dependencies(keyboard_teleop "rclcpp" "px4_msgs")

install(TARGETS landing_core velocity_setpoint_control camera_info_sync keyboard_teleop
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/read_tf_bag.py scripts/check_time_sync.py scripts/analyze_pad_bag.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_landing_core
    test/test_time_sync.cpp
    test/test_pad_kalman_filter.cpp
    test/test_pad_landing_controller.cpp
    test/test_patrol.cpp
    test/test_landing_reference.cpp
    test/test_robust_controller.cpp
    test/test_deck_motion.cpp)
  target_link_libraries(test_landing_core landing_core)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
