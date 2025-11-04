cmake_minimum_required(VERSION 3.8)
project(pi_robot_firmware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# --- Manually find the pigpio C library ---
find_path(PIGPIO_INCLUDE_DIR pigpio.h HINTS /usr/local/include)
find_library(PIGPIO_LIBRARY NAMES pigpio HINTS /usr/local/lib)

if(NOT PIGPIO_INCLUDE_DIR OR NOT PIGPIO_LIBRARY)
  message(FATAL_ERROR "pigpio library or headers not found. Please ensure it is installed in /usr/local/.")
endif()

add_library(pi_robot_firmware_hardware SHARED src/pi_robot_hardware.cpp)
target_include_directories(pi_robot_firmware_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PIGPIO_INCLUDE_DIR}
)
ament_target_dependencies(pi_robot_firmware_hardware
  "rclcpp"
  "hardware_interface"
  "pluginlib"
  "rclcpp_lifecycle"
)

target_link_libraries(pi_robot_firmware_hardware ${PIGPIO_LIBRARY})

install(TARGETS
  pi_robot_firmware_hardware
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}/
)

install(
    DIRECTORY urdf
    DESTINATION share/${PROJECT_NAME}/
)

install(
    DIRECTORY config
    DESTINATION share/${PROJECT_NAME}/
)

install(
  FILES plugin_description.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
