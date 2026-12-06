# clearpath_simulator

`clearpath_simulator` is the **simulation** half of the stack. It mirrors `clearpath_robot` but
targets [Gazebo](https://gazebosim.org) instead of real hardware, reusing the same `robot.yaml`,
`clearpath_config` parser, and `clearpath_common` descriptions so a robot behaves the same in sim
and on hardware.

```mermaid
flowchart LR
    yaml["robot.yaml"] --> config["clearpath_config"]
    config --> geng["clearpath_generator_gz<br/>(this repo)"]
    geng --> out["~/clearpath<br/>generated launch / params"]
    common["clearpath_common<br/>description + control"] --> gz
    out --> gz["clearpath_gz<br/>(this repo)"]
    gz --> sim["Gazebo simulation"]
```

- `clearpath_generator_gz` — generates the Gazebo launch and parameter files from the parsed config.
- `clearpath_gz` — simulation bringup, worlds, and assets (launched via `simulation.launch.py`).

## Documentation

- [Install the simulator](https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/install) and [run a simulation](https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/simulate).
- [Navigation demos](https://docs.clearpathrobotics.com/docs/ros/tutorials/navigation_demos/overview) — Nav2 / SLAM on top of the simulated robot.
- [Generators](https://docs.clearpathrobotics.com/docs/ros/config/generators) — how the simulation launch/param files are produced.

## Setup

Prerequisites:

- Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debians.html)

### Gazebo Harmonic

See [Gazebo Installation](https://gazebosim.org/docs/latest/ros_installation/) for more information
on installing Gazebo.

```bash
sudo apt-get install ros-${ROS_DISTRO}-ros-gz
```

### Workspace

```bash
mkdir ~/clearpath_ws/src -p
cd ~/clearpath_ws/src
git clone https://github.com/clearpathrobotics/clearpath_simulator.git
cd ~/clearpath_ws
rosdep install -r --from-paths src -i -y
colcon build --symlink-install
```

### Setup path

```bash
mkdir ~/clearpath
```

Copy your `robot.yaml` into `~/clearpath`

## Launch

```bash
ros2 launch clearpath_gz simulation.launch.py
```

### Headless

To run Gazebo without the GUI (e.g. on a server or in CI), set `headless:=true`. This starts the
Gazebo server only, with headless rendering so sensors still work without a display.

```bash
ros2 launch clearpath_gz simulation.launch.py headless:=true
```

## Worlds

The `clearpath_gz` package includes several simulation worlds. To select a specific world, use the
`world` launch parameter, e.g.

```bash
ros2 launch clearpath_gz simulation.launch.py world:=pipeline
```

Available worlds are:

| World                 | Description                                                                                                            | Screenshots                                      | Geographic Location      |
|-----------------------|------------------------------------------------------------------------------------------------------------------------|--------------------------------------------------|--------------------------|
| `construction`        | The same floorplan as the `office` world, but under construction. Features non-solid walls and debris piles.           | [construction screenshots](docs/construction.md) | Waterloo ON, Canada      |
| `empty`               | A flat ground plane with no barriers or structures.                                                                    |                                                  |                          |
| `office`              | The same floorplan as the `construction` world. Features narrow hallways, doorways, meeting rooms, and loading docks.  | [office screenshots](docs/office.md)             | Waterloo ON, Canada      |
| `orchard`             | An outdoor, agricultural environment featuring rows of trees. The terrain has small slopes, but is mostly flat.        | [orchard screenshots](docs/orchard.md)           | Nikea, Greece            |
| `pipeline`            | A rugged, outdoor environment featuring steeper hills, a river and bridge, a small cave, solar panels, and a pipeline. | [pipeline screenshots](docs/pipeline.md)         | Northern Alberta, Canada |
| `solar_farm`          | An outdoor, agricultural environment featuring gentle hills, a barn, rows of solar panels, and fences.                 | [solar farm screenshots](docs/solar_farm.md)     | Stonewall MB, Canada     |
| `warehouse` (default) | A flat, indoor warehouse environment. Features shelves and people.                                                     | [warehouse screenshots](docs/warehouse.md)       | Rio de Janeiro, Brazil   |

## Generator Tests

Changes to the generators in this repository (`clearpath_generator_gz`) may affect the
generated output for launch files and parameter files. The
[clearpath_generator_tests](https://github.com/clearpathrobotics/clearpath_generator_tests)
repository versions the expected output and validates it through CI.

Before merging, ensure a corresponding branch with the **same name** exists in
`clearpath_generator_tests` with regenerated samples. See the
[Development Workflow](https://github.com/clearpathrobotics/clearpath_generator_tests#development-workflow)
section of `clearpath_generator_tests` for the full process.

## Creating Map Tiles

The `orchard`, `pipeline`, and `solar_farm` worlds include geotagged TIF images in the `geotif`
directory. These images can be used to generate map tiles of the simulation environment, if
desired.

To generate the tiles, first install the `gdal-bin` package:

```bash
sudo apt install gdal-bin
```

Then run the following command to generate the tiles:

```bash
gdal2tiles.py $(ros2 pkg prefix clearpath_gz)/share/clearpath_gz/geotif/WORLD_geo.tif
```

substituting `WORLD` with `orchard`, `pipeline`, or `solar_farm`.

The generated files will be located in the current working directory in a new directory called
`WORLD_geo` (e.g. `pipeline_geo`).

Note that while the simulation worlds' locations have been chosen to be geographically similar to
the envrionments depicted, the simulations are wholly fictional locations; the generated tiles
will not mesh seamlessly into any satellite map of the region depicted.

## MuJoCo

`clearpath_mujoco` runs a `robot.yaml` in [MuJoCo](https://mujoco.org). It currently supports the
R100 platform with the Hokuyo UST, Intel RealSense and Stereolabs ZED sensors.

### Building with ROS 2 Jazzy

The `*_cpr_vendor` packages in [`vendor/`](vendor) download pinned upstream packages at configure
time and install them into the ROS Python path. The MuJoCo wheel is CPython 3.12 and Linux x86_64
only. The C++ plugins link the `libmujoco` shipped in that wheel when no system package is found.

[`deps.repos`](clearpath_mujoco/deps.repos) imports the matching `clearpath_common` and
`clearpath_config`. Install Git LFS first, since `clearpath_common` stores meshes in it:

```bash
sudo apt install git-lfs
cd ~/mujoco_ws/src
git clone -b rc/jazzy/2.10 https://github.com/clearpathrobotics/clearpath_simulator.git
vcs import --input clearpath_simulator/clearpath_mujoco/deps.repos .
cd ~/mujoco_ws
rosdep install -r --from-paths src -i -y
colcon build --symlink-install --packages-up-to clearpath_mujoco \
  --allow-overriding clearpath_config \
  $(colcon list --base-paths src/clearpath_common --names-only)
source install/setup.bash
ros2 launch clearpath_mujoco simulation.launch.py headless:=true
```

If a Pixi build left second copies of `clearpath_common` and `clearpath_config` in
`clearpath_simulator/deps/`, add a `COLCON_IGNORE` file there so colcon does not find duplicate
packages.

### Building with Pixi

The self-contained [Pixi](https://pixi.sh) environment needs no ROS install. It builds the vendor
packages using Python 3.12 on Linux x86_64.

Build once. This imports `clearpath_common` and `clearpath_config` into `deps/`:

```bash
cd clearpath_mujoco
pixi run build
```

Put a `robot.yaml` in the setup path (default `~/clearpath/`), for example:

```yaml
serial_number: r100-0000
version: 0
system:
  hosts:
    - hostname: cpr-r100-0000
      ip: 192.168.131.1
  ros2:
    namespace: r100_0000
platform:
  controller: ps4
  mcu:
    protocol: proton
sensors:
  lidar2d:
    - model: hokuyo_ust
      parent: chassis_link
      xyz: [0.3922, 0.0, 0.1856]
  camera:
    - model: intel_realsense
      parent: chassis_link
      xyz: [0.45, 0.0, 0.25]
      ros_parameters:
        intel_realsense:
          device_type: d435
```

Launch the simulation. It regenerates the launch and parameter files in the setup path on every run:

```bash
pixi run sim                                    # with the MuJoCo viewer
pixi run sim headless:=true
pixi run sim setup_path:=/path/to/setup/        # another setup path; keep the trailing slash
```

The environment uses CycloneDDS, so run other ROS tools through `pixi run` or `pixi shell`. To drive:

```bash
pixi run ros2 topic pub -r 20 /r100_0000/cmd_vel geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.2}}}"
```

Sensors publish under `/<namespace>/sensors/` and odometry on `/<namespace>/platform/odom`.

The world, not the robot, publishes `/clock`. A custom world must host the `mujoco.clock` plugin
as [`worlds/empty.xml`](clearpath_mujoco/worlds/empty.xml) does, or nodes using sim time never start.
