# mujoco_plugin_common

Shared library for the MuJoCo ROS 2 engine plugins. Provides the plugin
registrar, the `BaseMujocoPlugin` base class, config parsing helpers and thin
accessors over `mjModel`/`mjData`.

It builds no plugin of its own; the other `mujoco_*_plugin` packages depend on
it.

## ROS config keys

Every ROS plugin also accepts these optional `<config>` keys:

| Key | Meaning |
| --- | --- |
| `namespace` | Namespace of the plugin's node, e.g. `r100_0000` |
| `remappings` | Whitespace-separated `from:=to` rules, e.g. `/tf:=tf /tf_static:=tf_static` |

```xml
<extension>
  <plugin plugin="mujoco.odometry">
    <instance name="ground_truth">
      <config key="body" value="base_link"/>
      <config key="namespace" value="r100_0000"/>
      <config key="remappings" value="/tf:=tf /tf_static:=tf_static"/>
    </instance>
  </plugin>
</extension>
```
