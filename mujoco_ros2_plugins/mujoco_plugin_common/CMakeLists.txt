cmake_minimum_required(VERSION 3.16)
project(mujoco_plugin_common LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
include(cmake/mujoco_plugin_common-extras.cmake)

# Shared helper library for the engine plugins.
add_library(${PROJECT_NAME}
  src/mujoco_handle.cpp
  src/plugin_common.cpp
  src/plugin_registrar.cpp
)
# The plugins link this static lib into their .so, so its objects need to be PIC.
set_target_properties(${PROJECT_NAME} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME} PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  mujoco::mujoco
  rclcpp::rclcpp
  ament_index_cpp::ament_index_cpp
)
ament_target_dependencies(${PROJECT_NAME} PUBLIC geometry_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp ament_index_cpp geometry_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_plugin_common test/test_plugin_common.cpp)
  target_link_libraries(test_plugin_common ${PROJECT_NAME})

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # The plugins keep their own brace style rather than uncrustify's
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package(CONFIG_EXTRAS cmake/mujoco_plugin_common-extras.cmake)
