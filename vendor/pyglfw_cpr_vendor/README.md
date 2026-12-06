# pyglfw_cpr_vendor

Installs the [pyGLFW](https://github.com/FlorianRhiem/pyGLFW) 2.11.0 Python bindings (MIT), which
`mujoco.viewer` imports as `glfw`. The source distribution is downloaded at configure time and its
SHA-256 is verified.

The source distribution does not bundle a GLFW library, so the bindings load the system
`libglfw.so.3` from the Ubuntu `libglfw3` package.
