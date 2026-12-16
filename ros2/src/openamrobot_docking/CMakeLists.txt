cmake_minimum_required(VERSION 3.8)
project(openamrobot_docking)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(detected_dock_pose_publisher src/detected_dock_pose_publisher.cpp)
ament_target_dependencies(detected_dock_pose_publisher
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
)

install(TARGETS detected_dock_pose_publisher
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/camera_info_sync.py
  scripts/dock_trigger.py
  scripts/apriltag_gate.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config docs models media
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  # Regression for platform-sw#125 review (P1): the docking server must be
  # launched with remappings=[('cmd_vel', 'cmd_vel_dock')]. DockingServer
  # publishes on the relative topic "cmd_vel", so without the remap its
  # velocity commands land on the final /cmd_vel, bypassing collision_monitor
  # and leaving twist_mux's cmd_vel_dock input (priority 20) unused.
  ament_add_pytest_test(test_docking_launch_remap test/test_docking_launch_remap.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_dock_trigger_forward_scan_angle
    test/test_dock_trigger_forward_scan_angle.py
    TIMEOUT 60
  )
  ament_add_pytest_test(test_dock_trigger_cancel
    test/test_dock_trigger_cancel.py
    TIMEOUT 60
  )
endif()

ament_package()
