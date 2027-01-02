cmake_minimum_required(VERSION 3.8)
project(rsi_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(my_project_interfaces REQUIRED)
find_package(runtime_logging_core REQUIRED)

add_executable(rsi_node
  src/rsi_node.cpp
)
target_compile_features(rsi_node PUBLIC cxx_std_17)
target_include_directories(rsi_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

ament_target_dependencies(
  rsi_node
  rclcpp
  std_msgs
  my_project_interfaces
  runtime_logging_core
)

install(TARGETS rsi_node
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)

  ament_add_gtest(test_startup_preheat test/test_startup_preheat.cpp)
  target_include_directories(test_startup_preheat PRIVATE include)
  target_compile_features(test_startup_preheat PRIVATE cxx_std_17)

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
