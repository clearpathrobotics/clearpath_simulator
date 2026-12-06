# mujoco_clock_plugin

MuJoCo engine plugin that publishes simulation time on `/clock` so ROS 2 nodes
can run with `use_sim_time`.

## Use

Add the plugin to your MJCF:

```xml
<extension>
  <plugin plugin="mujoco.clock">
    <instance name="clock">
      <config key="rate" value="100"/>
    </instance>
  </plugin>
</extension>
```
