cmake_minimum_required(VERSION 3.8)
project(zlac8015d_cpp)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

include_directories(include)

# ================= DRIVER LIBRARY =================
add_library(zlac_driver
  src/zlac_driver.cpp
)

target_include_directories(zlac_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(zlac_driver modbus)

ament_target_dependencies(zlac_driver rclcpp)

# ================= TEST / EXAMPLE NODES =================
add_executable(zlac_node
  example/zlac_node.cpp
)

add_executable(zlac_test_node
  example/zlac_test_node.cpp
)

target_link_libraries(zlac_node zlac_driver modbus)
target_link_libraries(zlac_test_node zlac_driver modbus)

ament_target_dependencies(zlac_node rclcpp)
ament_target_dependencies(zlac_test_node rclcpp)

# ================= INSTALL =================

# 🔥 EXPORT ONLY LIBRARY
install(TARGETS 
  zlac_driver
  EXPORT export_zlac_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib
)

# 🔥 INSTALL executables separately (NO EXPORT)
install(TARGETS
  zlac_node
  zlac_test_node
  DESTINATION lib/${PROJECT_NAME}
)

# 🔥 INSTALL HEADERS
install(DIRECTORY include/
  DESTINATION include/
)

# ================= EXPORT =================
ament_export_targets(export_zlac_driver HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(zlac_driver)
ament_export_dependencies(rclcpp)

ament_package()