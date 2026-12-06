cmake_minimum_required(VERSION 3.16)
project(mujoco_camera_plugin LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mujoco_plugin_common REQUIRED)
find_package(glfw3 REQUIRED)

# OpenGL / EGL provide the offscreen rendering contexts.
find_library(EGL_LIBRARY EGL REQUIRED)
find_library(GL_LIBRARY GL REQUIRED)

# Plugin shared library. Loaded via dlopen by MuJoCo, never linked directly.
add_library(${PROJECT_NAME} SHARED
  src/mujoco_camera_plugin.cpp
  src/camera_renderer.cpp
)
target_include_directories(${PROJECT_NAME} PRIVATE include)
target_link_libraries(${PROJECT_NAME} PRIVATE
  mujoco::mujoco
  mujoco_plugin_common::mujoco_plugin_common
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  glfw
  ${EGL_LIBRARY}
  ${GL_LIBRARY}
)

install(TARGETS ${PROJECT_NAME}
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)

# Opt in to being discovered and loaded as a MuJoCo engine plugin.
ament_index_register_resource("mujoco_engine_plugin")

if(BUILD_TESTING)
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

ament_package()
