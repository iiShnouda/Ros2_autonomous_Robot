cmake_minimum_required(VERSION 3.8)
project(my_robot)

find_package(ament_cmake        REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp             REQUIRED)
find_package(nav_msgs           REQUIRED)
find_package(geometry_msgs      REQUIRED)
find_package(sensor_msgs        REQUIRED)
find_package(tf2                REQUIRED)
find_package(tf2_ros            REQUIRED)
find_package(tf2_geometry_msgs  REQUIRED)

# ── Executable: differential drive odometry node ─────────────────────────────
add_executable(differential_drive_odometry
  src/differential_drive.cpp)

target_include_directories(differential_drive_odometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(differential_drive_odometry
  rclcpp nav_msgs geometry_msgs sensor_msgs tf2 tf2_ros tf2_geometry_msgs)

target_compile_features(differential_drive_odometry PUBLIC cxx_std_17)

# ── Python executable ─────────────────────────────────────────────────────────
install(PROGRAMS
  launch/autonomous_explorer.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME autonomous_explorer)

# ── Install compiled binaries ─────────────────────────────────────────────────
install(TARGETS
  differential_drive_odometry
  DESTINATION lib/${PROJECT_NAME})

# ── Install resource directories ──────────────────────────────────────────────
install(DIRECTORY
  description launch config worlds maps include
  DESTINATION share/${PROJECT_NAME})

ament_package()
