cmake_minimum_required(VERSION 3.5)
project(velocity_pub)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)

install(
    DIRECTORY
      scripts
      launch
    DESTINATION
      share/${PROJECT_NAME}/
  )

install(
    PROGRAMS
    scripts/robot_control.py
    scripts/uatv_steering.py
    scripts/twist_to_ackermann.py
    scripts/odom_publisher.py
    launch/four_ws_control.launch.py
    launch/uatv_steering.launch.py
    DESTINATION lib/${PROJECT_NAME}
  )

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
