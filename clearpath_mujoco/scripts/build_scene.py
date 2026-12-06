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

"""
Compose a MuJoCo scene from an isolated world MJCF and a robot MJCF.

The world (ground plane, lighting, obstacles) is authored as a standalone MJCF that
never references a robot. The robot MJCF is merged into the world at a requested pose.
``MjSpec.attach`` drops the robot's ``<option>`` and engine ``<extension>`` plugins, so
the trees are merged directly instead, reusing the same singleton-union rule the URDF
converter applies to native ``<mujoco>`` blocks.
"""

import argparse
from dataclasses import dataclass
import logging
import math
from pathlib import Path
from xml.etree.ElementTree import Element

from ament_index_python.packages import get_package_share_directory
from mjcf_utils import merge_model_sections, parse_xml, resolve_asset_paths, serialize_mjcf


LOGGER = logging.getLogger(Path(__file__).stem)

DEFAULT_WORLD = Path(get_package_share_directory('clearpath_mujoco')) / 'worlds' / 'empty.xml'


@dataclass(frozen=True)
class Pose:
    """Planar placement of a robot base in the world frame."""

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0

    def quaternion(self) -> tuple[float, float, float, float]:
        """Return the yaw rotation as a ``(w, x, y, z)`` quaternion."""
        half_yaw = self.yaw / 2.0
        return (math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw))

    def mjcf_attributes(self) -> dict[str, str]:
        """Return mjcf compatible ``pos`` and ``quat`` attributes for this pose."""
        qw, qx, qy, qz = self.quaternion()
        return {
            'pos': f'{self.x:.10g} {self.y:.10g} {self.z:.10g}',
            'quat': f'{qw:.10g} {qx:.10g} {qy:.10g} {qz:.10g}',
        }


def build_scene(world_mjcf_path: Path, robot_mjcf_path: Path, pose: Pose) -> str:
    """Return an MJCF scene placing the robot MJCF into the world MJCF at ``pose``."""
    world = _load_mjcf(world_mjcf_path, 'world MJCF')
    resolve_asset_paths(world, world_mjcf_path.parent)
    robot = _load_mjcf(robot_mjcf_path, 'robot MJCF')
    resolve_asset_paths(robot, robot_mjcf_path.parent)

    # Place the robot at the pose
    robot_worldbody = robot.find('worldbody')
    if robot_worldbody is not None:
        _place_robot(robot_worldbody, pose)
    # Merge the robot into the world
    merge_model_sections(world, robot)

    # Name the composed model "scene"
    world.set('model', 'scene')
    if world.find('worldbody') is None:
        raise ValueError('composed scene has no <worldbody>; world and robot contributed none')
    # Serialize the scene back to text
    return serialize_mjcf(world)


def _load_mjcf(path: Path, label: str) -> Element:
    """Read and parse an MJCF file into an element tree, failing loudly if missing."""
    if not path.is_file():
        raise FileNotFoundError(f'{label} not found: {path}')
    return parse_xml(path.read_text(), f"{label} '{path}'")


def _place_robot(worldbody: Element, pose: Pose) -> None:
    """Nest the robot's worldbody content under a ``<frame>`` placed at ``pose``."""
    worldbody_children = list(worldbody)
    if not worldbody_children:
        return
    # Move the robot's top-level elements under a single posed frame.
    frame = Element('frame', pose.mjcf_attributes())
    for child in worldbody_children:
        worldbody.remove(child)
        frame.append(child)
    worldbody.append(frame)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        '--world-mjcf-path',
        type=Path,
        default=DEFAULT_WORLD,
        help=f'Path to world MJCF file (default: {DEFAULT_WORLD})',
    )
    parser.add_argument(
        '--robot-mjcf-path',
        type=Path,
        required=True,
        help='Path to a prebuilt robot MJCF file to place into the world',
    )
    parser.add_argument('-x', type=float, default=0.0, help='Robot base x in the world frame')
    parser.add_argument('-y', type=float, default=0.0, help='Robot base y in the world frame')
    parser.add_argument('-z', type=float, default=0.0, help='Robot base z in the world frame')
    parser.add_argument('-Y', '--yaw', type=float, default=0.0, help='Robot base yaw in radians')
    parser.add_argument(
        '-o', '--output', type=Path, required=True, help='Where to write the composed scene MJCF'
    )
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format='%(name)s: %(message)s')
    scene = build_scene(
        args.world_mjcf_path, args.robot_mjcf_path, Pose(args.x, args.y, args.z, args.yaw)
    )
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(scene)
    LOGGER.info('wrote scene MJCF to %s', args.output)


if __name__ == '__main__':
    main()
