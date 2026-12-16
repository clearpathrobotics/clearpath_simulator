# mujoco_camera_plugin

MuJoCo engine plugin that publishes a MuJoCo camera as ROS 2 image, depth and
`CameraInfo` topics.

## Use

Attach the plugin to a camera in your MJCF:

```xml
<extension>
  <plugin plugin="mujoco.camera">
    <instance name="front_camera">
      <config key="camera" value="front_camera"/>
      <config key="topic" value="/camera/image"/>
      <config key="depth_topic" value="/camera/depth"/>
      <config key="info_topic" value="/camera/camera_info"/>
      <config key="frame_id" value="camera_link"/>
      <config key="rate" value="30"/>
    </instance>
  </plugin>
</extension>
```
