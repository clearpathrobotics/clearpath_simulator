# mujoco_lidar_cpr_vendor

Installs the pure-Python [MuJoCo-LiDAR](https://github.com/TATP-233/MuJoCo-LiDAR) 0.3.5 wheel (MIT)
into the ROS Python path. The wheel is downloaded at configure time and its SHA-256 is verified.

Only the CPU and Warp ray-tracing backends are supported. The Taichi and JAX backends, and the
keyboard helpers in `mj_lidar_utils` that need pynput and SciPy, are not installed as dependencies.
