# mujoco_ros2_control_plugin

Runs `ros2_control` inside MuJoCo. It is a MuJoCo engine plugin that, on every
simulation step, drives the `controller_manager` (read → update → write).

MuJoCo counterpart of `gz_ros2_control`.

## Use

Add the plugin to your MJCF and point it at your controllers file:

```xml
<extension>
  <plugin plugin="mujoco.ros2_control">
    <instance name="ros2_control">
      <config key="parameters" value="/path/to/controllers.yaml"/>
    </instance>
  </plugin>
</extension>
```

With the `namespace` key the `controller_manager` runs under that namespace, and
the `remappings` are passed on to every controller it loads, like the `<ros>`
block of `gz_ros2_control`.

Like `gz_ros2_control`, joints start at the `initial_value` of their `position`
and `velocity` state interfaces. Every commanded joint needs a MuJoCo actuator.
