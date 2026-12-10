cmake_minimum_required(VERSION 3.8)
project(tabletop_unbag)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(rosidl_runtime_cpp REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rcutils REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(flir_camera_msgs REQUIRED)
find_package(mcap_vendor REQUIRED)
find_package(rosidl_runtime_c REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(fastcdr REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FFMPEG REQUIRED IMPORTED_TARGET libavcodec libavformat libavutil libswscale)

add_executable(unbag src/main.cpp src/unbagger.cpp src/schema_preflight.cpp src/handlers/csv_handler.cpp
                     src/handlers/image_handler.cpp src/handlers/video_handler.cpp)

target_include_directories(
  unbag PRIVATE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                ${OpenCV_INCLUDE_DIRS})

ament_target_dependencies(
  unbag
  rclcpp
  rosbag2_cpp
  rosbag2_storage
  rosidl_typesupport_introspection_cpp
  rosidl_runtime_cpp
  rcpputils
  rcutils
  sensor_msgs
  flir_camera_msgs
  mcap_vendor
  rosidl_runtime_c
  cv_bridge)

target_link_libraries(unbag fastcdr ${OpenCV_LIBS} Threads::Threads PkgConfig::FFMPEG)

install(TARGETS unbag DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(mcap_integrity test/test_mcap_integrity.py TIMEOUT 90)
  # This repo formats C++ with clang-format and CMake with cmake-format /
  # cmake-lint (see .pre-commit-config.yaml). Those conflict with the ament
  # style linters (uncrustify/cpplint use K&R + 80 cols), so skip the style
  # linters here and keep the non-style checks (copyright, cppcheck, xmllint).
  set(ament_cmake_uncrustify_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  # Keep Flake8's non-conflicting checks, with the same quote, import and
  # slice conventions as the repository's Ruff hooks.
  set(ament_cmake_flake8_CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/test/ament_flake8.ini")
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
