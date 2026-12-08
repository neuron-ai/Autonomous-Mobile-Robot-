cmake_minimum_required(VERSION 3.8)
project(robot_firmware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ================= PACKAGES =================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(zlac8015d_cpp REQUIRED)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSERIAL REQUIRED libserial)

include_directories(${LIBSERIAL_INCLUDE_DIRS})

# ================= EXECUTABLES =================
add_executable(diff_drive_node
  script/diff_drive_node.cpp
)

add_executable(imu_node
  script/imu_drive.cpp
)

add_executable(imu085_node 
  script/imu085_drive.cpp
)

# ================= DEPENDENCIES =================
ament_target_dependencies(diff_drive_node
  rclcpp
  std_srvs
  geometry_msgs
  nav_msgs
  tf2_ros
  zlac8015d_cpp   # 🔥 IMPORTANT
)

ament_target_dependencies(imu_node
  rclcpp
  sensor_msgs
)

ament_target_dependencies(imu085_node 
  rclcpp 
  sensor_msgs
)

# ================= INSTALL =================
install(TARGETS
  diff_drive_node
  imu_node
  imu085_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()