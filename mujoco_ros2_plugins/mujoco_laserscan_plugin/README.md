# mujoco_laserscan_plugin

MuJoCo engine plugin that publishes a ray/rangefinder sensor as a ROS 2
`sensor_msgs/LaserScan`.

## Use

Attach the plugin to a site that hosts the rangefinder sensors in your MJCF:

```xml
<extension>
  <plugin plugin="mujoco.laserscan">
    <instance name="lidar">
      <config key="site" value="lidar_site"/>
      <config key="topic" value="/scan"/>
      <config key="frame_id" value="laser_link"/>
      <config key="range_min" value="0.05"/>
      <config key="range_max" value="10.0"/>
      <config key="angle_min" value="-1.5708"/>
      <config key="angle_max" value="1.5708"/>
      <config key="rate" value="10"/>
    </instance>
  </plugin>
</extension>
```
