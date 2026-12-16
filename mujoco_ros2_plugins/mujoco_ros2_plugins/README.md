# mujoco_ros2_plugins

Meta-package that groups the MuJoCo ROS 2 engine plugins.

## Packages

- [mujoco_plugin_common](mujoco_plugin_common/README.md) — shared registrar, base class and helpers.
- [mujoco_ros2_control_plugin](mujoco_ros2_control_plugin/README.md) — runs `ros2_control` inside MuJoCo.
- [mujoco_camera_plugin](mujoco_camera_plugin/README.md) — camera image/depth/info topics.
- [mujoco_laserscan_plugin](mujoco_laserscan_plugin/README.md) — `LaserScan` from rangefinder sensors.
- [mujoco_odometry_plugin](mujoco_odometry_plugin/README.md) — body odometry and TF.
- [mujoco_clock_plugin](mujoco_clock_plugin/README.md) — simulation `/clock`.
