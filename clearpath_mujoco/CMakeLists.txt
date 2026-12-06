cmake_minimum_required(VERSION 3.8)
project(clearpath_mujoco)

find_package(ament_cmake REQUIRED)

# The scripts import each other by module name, so they are installed side by side.
install(
  PROGRAMS
    scripts/build_scene.py
    scripts/sim_startup.py
    scripts/urdf_to_mjcf.py
  DESTINATION lib/${PROJECT_NAME}
)
install(
  FILES
    scripts/mjcf_utils.py
    scripts/mujoco_imu_ros2.py
    scripts/mujoco_lidar_ros2.py
    scripts/sim_utils.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_scripts test/test_scripts.py
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/scripts)

  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # No C++ here; cppcheck and uncrustify would only pick up the local .pixi environment
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
