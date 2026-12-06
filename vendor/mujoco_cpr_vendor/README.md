# mujoco_cpr_vendor

Installs the [MuJoCo](https://mujoco.org) 3.17.0 CPython 3.12 Linux x86_64 wheel (Apache-2.0) into
the ROS Python path. The wheel is downloaded at configure time and its SHA-256 is verified.

The wheel also ships `libmujoco.so` and the C headers. `mujoco_plugin_common` links the C++
plugins against that library, so the plugins and the Python bindings always load the same
`libmujoco`.
