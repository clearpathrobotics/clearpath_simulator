# mujoco_odometry_plugin

MuJoCo engine plugin that publishes a body's pose and twist as ROS 2
`nav_msgs/Odometry`, optionally broadcasting the matching TF.

## Use

Attach the plugin to the body you want to track in your MJCF:

```xml
<extension>
  <plugin plugin="mujoco.odometry">
    <instance name="odometry">
      <config key="body" value="base_link"/>
      <config key="topic" value="/odom"/>
      <config key="frame_id" value="odom"/>
      <config key="child_frame_id" value="base_link"/>
      <config key="rate" value="50"/>
      <config key="broadcast_tf" value="true"/>
    </instance>
  </plugin>
</extension>
```
