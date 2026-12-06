#!/usr/bin/env python3

# Software License Agreement (BSD)
#
# @author    Ahmed Hamouda <ahmed.hamouda@rockwellautomation.com>
# @copyright (c) 2026, Rockwell Automation Technologies, Inc., All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * Neither the name of Rockwell Automation Technologies nor the names of its contributors
#   may be used to endorse or promote products derived from this software
#   without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

"""Compose a MuJoCo scene from a world and the robot's description, then run it with ROS 2."""

import argparse
from pathlib import Path
import signal
import sys
import threading

from build_scene import build_scene, DEFAULT_WORLD, Pose
import mujoco
import mujoco.viewer
from mujoco_imu_ros2 import ImuArray
from mujoco_lidar_ros2 import LidarArray
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from sim_utils import (
    load_engine_plugin_libraries,
    SimSensor,
    SimulationClock,
    step_sim,
    throttle_to_realtime,
)
from urdf_to_mjcf import convert_urdf_to_mjcf, DEFAULT_TOPIC


ROBOT_MJCF_NAME = 'robot.mjcf.xml'
SCENE_MJCF_NAME = 'scene.mjcf.xml'


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        '--robot-mjcf-path',
        type=Path,
        default=None,
        help='Path to a prebuilt robot MJCF. Overrides --robot-description-path/-topic.',
    )
    parser.add_argument(
        '--robot-description-path',
        type=Path,
        default=None,
        help='URDF or xacro file to generate the robot model from.',
    )
    parser.add_argument(
        '--robot-description-topic',
        default=DEFAULT_TOPIC,
        help=(
            'robot_description topic to generate the model from, relative to --namespace '
            f'(default: {DEFAULT_TOPIC})'
        ),
    )
    parser.add_argument(
        '--namespace', default='', help='Robot namespace for this node and its LiDAR/IMU topics'
    )
    parser.add_argument(
        '--world-mjcf-path',
        type=Path,
        default=DEFAULT_WORLD,
        help=f'World MJCF to place the robot into (default: {DEFAULT_WORLD})',
    )
    parser.add_argument('-x', type=float, default=0.0, help='Robot base x in the world frame')
    parser.add_argument('-y', type=float, default=0.0, help='Robot base y in the world frame')
    parser.add_argument('-z', type=float, default=0.0, help='Robot base z in the world frame')
    parser.add_argument('-Y', '--yaw', type=float, default=0.0, help='Robot base yaw in radians')
    parser.add_argument(
        '--output-dir',
        type=Path,
        required=True,
        help=f'Where to write the generated {ROBOT_MJCF_NAME} and {SCENE_MJCF_NAME}',
    )
    parser.add_argument(
        '--headless',
        action='store_true',
        help='Run without MuJoCo viewer (faster for benchmarking/CI)',
    )
    parser.add_argument(
        '--no-ros2-control',
        action='store_true',
        help='Generate robot MJCF without the mujoco.ros2_control plugin (bare-physics teleop)',
    )
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    # Signals are handled here so the loop can stop between steps, not mid-publish in rclpy.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('sim_startup', namespace=args.namespace)
    try:
        # Model and data are freed on return, so plugin GL windows and ROS threads close first.
        _simulate(args, node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _simulate(args: argparse.Namespace, node: Node) -> None:
    """Build the scene and run it until the viewer closes or SIGINT/SIGTERM arrives."""
    robot_mjcf_path = _get_robot_mjcf_path(args, node)
    pose = Pose(args.x, args.y, args.z, args.yaw)
    scene = build_scene(args.world_mjcf_path, robot_mjcf_path, pose)
    scene_mjcf_path = args.output_dir / SCENE_MJCF_NAME
    scene_mjcf_path.parent.mkdir(parents=True, exist_ok=True)
    scene_mjcf_path.write_text(scene)
    scene_path = str(scene_mjcf_path)
    node.get_logger().info(
        f"Composed scene from world '{args.world_mjcf_path}' and spawned robot at "
        f"({pose.x}, {pose.y}, {pose.z}, yaw={pose.yaw}) into '{scene_path}'"
    )

    # Register mujoco engine plugins before model compilation.
    load_engine_plugin_libraries()

    try:
        model = mujoco.MjModel.from_xml_path(scene_path)
    except Exception as error:
        node.get_logger().error(f"Failed to compile scene MJCF '{scene_path}': {error}")
        raise
    data = mujoco.MjData(model)

    # Build the LiDARs and IMUs declared in the scene XML.
    sensors = (
        LidarArray.from_xml(model, scene_path, node),
        ImuArray.from_xml(model, scene_path, node),
    )

    node.get_logger().info(
        f"viewer host for '{scene_path}' (timestep {model.opt.timestep:.4f} s). "
        'Close the window to stop.'
    )

    stop = threading.Event()
    for signal_number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signal_number, lambda *_: stop.set())

    if args.headless:
        node.get_logger().info('Running in headless mode (no viewer)')
        _run_headless(model, data, sensors, stop)
    else:
        _run_with_viewer(model, data, sensors, stop)
    node.get_logger().info('Simulation stopped')


def _get_robot_mjcf_path(args: argparse.Namespace, node: Node) -> Path:
    """Return the robot MJCF file path: a prebuilt file, or one generated from a URDF source."""
    if args.robot_mjcf_path:
        if not args.robot_mjcf_path.is_file():
            raise FileNotFoundError(f'--robot-mjcf-path not found: {args.robot_mjcf_path}')
        return args.robot_mjcf_path
    generated_path = args.output_dir / ROBOT_MJCF_NAME
    convert_urdf_to_mjcf(
        urdf_path=args.robot_description_path,
        topic=args.robot_description_topic,
        output_path=generated_path,
        no_ros2_control=args.no_ros2_control,
        node=node,
    )
    if not generated_path.is_file():
        raise FileNotFoundError(f'robot MJCF generation left no file at {generated_path}')
    return generated_path


def _run_headless(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    sensors: tuple[SimSensor, ...],
    stop: threading.Event,
) -> None:
    """Run simulation without viewer for maximum performance."""
    clock = SimulationClock.start(data.time)
    while not stop.is_set():
        clock.rebase_if_reset(data.time, sensors)
        step_sim(model, data, sensors, clock.sim_t0, clock.wall_t0)
        throttle_to_realtime(data.time, clock.sim_t0, clock.wall_t0)
        clock.last_sim_time = data.time


def _run_with_viewer(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    sensors: tuple[SimSensor, ...],
    stop: threading.Event,
) -> None:
    """Run with the interactive MuJoCo viewer, returning only after the viewer has torn down."""
    clock = SimulationClock.start(data.time)
    threads_before = set(threading.enumerate())
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer_threads = set(threading.enumerate()) - threads_before
        while not stop.is_set() and viewer.is_running():
            clock.rebase_if_reset(data.time, sensors)
            step_sim(model, data, sensors, clock.sim_t0, clock.wall_t0)
            viewer.sync()
            clock.rebase_if_reset(data.time, sensors)
            throttle_to_realtime(data.time, clock.sim_t0, clock.wall_t0)
            clock.last_sim_time = data.time
    # close() only requests exit; the daemon render thread still owns the window and GL context.
    for thread in viewer_threads:
        thread.join()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
