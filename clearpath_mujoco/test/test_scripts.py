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

"""Unit tests for the MJCF helpers, scene composition and sensor config parsing."""

import math
from pathlib import Path
from types import SimpleNamespace
from xml.etree import ElementTree

from build_scene import build_scene, Pose
from mjcf_utils import merge_element, resolve_asset_paths, strip_plugin
from mujoco_imu_ros2 import Imu, ImuArray, parse_imu_configs
from mujoco_lidar_ros2 import _rays, Lidar, LidarArray, parse_lidar_configs, RayBackend
import numpy as np
import pytest
from sim_utils import SimulationClock


def write_custom_text(tmp_path: Path, name: str, data: str) -> str:
    """Write an MJCF holding one <custom><text> entry and return its path."""
    path = tmp_path / 'model.xml'
    path.write_text(f'<mujoco><custom><text name="{name}" data="{data}"/></custom></mujoco>')
    return str(path)


def test_merge_unions_singletons_and_rejects_conflicts() -> None:
    parent = ElementTree.fromstring('<mujoco><option timestep="0.002"/></mujoco>')
    merge_element(parent, ElementTree.fromstring('<option integrator="implicitfast"/>'))
    options = parent.findall('option')
    assert len(options) == 1
    assert options[0].attrib == {'timestep': '0.002', 'integrator': 'implicitfast'}

    with pytest.raises(ValueError, match='timestep'):
        merge_element(parent, ElementTree.fromstring('<option timestep="0.001"/>'))


def test_resolve_asset_paths(tmp_path: Path) -> None:
    root = ElementTree.fromstring(
        '<robot>'
        '<mesh file="meshes/a.stl"/>'
        '<mesh filename="meshes/b.dae"/>'
        '<mesh file="file:///abs/c.stl"/>'
        '<mesh file="/abs/d.stl"/>'
        '<mesh file="package://ament_index_python/package.xml"/>'
        '</robot>'
    )
    resolve_asset_paths(root, tmp_path)
    a, b, c, d, e = (mesh.get('file') or mesh.get('filename') for mesh in root)
    assert a == str(tmp_path.resolve() / 'meshes/a.stl')
    assert b == str(tmp_path.resolve() / 'meshes/b.dae')
    assert c == '/abs/c.stl'
    assert d == '/abs/d.stl'
    assert Path(e).is_file()


def test_resolve_asset_paths_preserves_compiler_directories(tmp_path: Path) -> None:
    root = ElementTree.fromstring(
        '<mujoco><compiler assetdir="assets" meshdir="meshes" texturedir="textures"/>'
        '<asset><mesh file="obstacle.stl"/><hfield file="terrain.bin"/>'
        '<texture file="floor.png"/></asset></mujoco>'
    )

    resolve_asset_paths(root, tmp_path)

    mesh, hfield, texture = root.findall('asset/*')
    assert mesh.get('file') == str(tmp_path.resolve() / 'meshes/obstacle.stl')
    assert hfield.get('file') == str(tmp_path.resolve() / 'meshes/terrain.bin')
    assert texture.get('file') == str(tmp_path.resolve() / 'textures/floor.png')
    assert root.find('compiler').attrib == {}


def test_resolve_asset_paths_uses_assetdir_as_fallback(tmp_path: Path) -> None:
    root = ElementTree.fromstring(
        '<mujoco><compiler assetdir="assets"/><asset>'
        '<mesh file="obstacle.stl"/><texture file="floor.png"/></asset></mujoco>'
    )

    resolve_asset_paths(root, tmp_path)

    mesh, texture = root.findall('asset/*')
    assert mesh.get('file') == str(tmp_path.resolve() / 'assets/obstacle.stl')
    assert texture.get('file') == str(tmp_path.resolve() / 'assets/floor.png')


def test_resolve_asset_paths_resolves_compiler_directory_uris(tmp_path: Path) -> None:
    root = ElementTree.fromstring(
        '<mujoco><compiler meshdir="package://ament_index_python"'
        ' texturedir="file:///abs/textures"/><asset>'
        '<mesh file="package.xml"/><texture file="floor.png"/></asset></mujoco>'
    )

    resolve_asset_paths(root, tmp_path)

    mesh, texture = root.findall('asset/*')
    assert Path(mesh.get('file')).is_file()
    assert texture.get('file') == '/abs/textures/floor.png'


def test_strip_plugin_removes_declaration_instance_and_empty_host() -> None:
    root = ElementTree.fromstring(
        '<mujoco>'
        '<extension><plugin plugin="mujoco.clock"/></extension>'
        '<worldbody><body name="host"><plugin plugin="mujoco.clock"/></body></worldbody>'
        '</mujoco>'
    )
    strip_plugin(root, 'mujoco.clock')
    assert root.find('.//plugin') is None
    assert root.find('.//body') is None


def test_build_scene_places_robot_under_posed_frame(tmp_path: Path) -> None:
    world = tmp_path / 'world.xml'
    world.write_text(
        '<mujoco><worldbody><geom name="floor" type="plane" size="1 1 1"/></worldbody></mujoco>'
    )
    robot = tmp_path / 'robot.xml'
    robot.write_text('<mujoco><worldbody><body name="base_link"/></worldbody></mujoco>')

    scene = ElementTree.fromstring(
        build_scene(world, robot, Pose(1.0, 2.0, 0.5, math.pi)).split('\n', 1)[1]
    )
    assert scene.get('model') == 'scene'
    frame = scene.find('worldbody/frame')
    assert frame.get('pos') == '1 2 0.5'
    qw, qx, qy, qz = (float(value) for value in frame.get('quat').split())
    assert (qw, qx, qy) == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)
    assert qz == pytest.approx(1.0)
    assert frame.find('body').get('name') == 'base_link'
    assert scene.find("worldbody/geom[@name='floor']") is not None


def test_parse_lidar_config(tmp_path: Path) -> None:
    path = write_custom_text(
        tmp_path,
        'lidar_front',
        'site=front_site pattern=hokuyo_ust_540 rate=40 cutoff=25 '
        'min_angle=-1.5 max_angle=1.5 min_range=0.05',
    )
    (cfg,) = parse_lidar_configs(path)
    assert cfg.site == 'front_site'
    assert cfg.ray_backend == RayBackend.WARP
    assert cfg.frame == 'front_site'
    assert cfg.rate == 40.0
    assert cfg.cutoff == 25.0
    assert (cfg.min_angle, cfg.max_angle, cfg.min_range) == (-1.5, 1.5, 0.05)


@pytest.mark.parametrize(
    'data, error',
    [
        ('site=s pattern=vlp32 rate=0', 'rate must be > 0'),
        ('pattern=vlp32', 'missing required'),
        ('site=s pattern=vlp32 rate', 'malformed'),
        ('site=s pattern=vlp32 backend=gpu', 'unknown backend'),
    ],
)
def test_parse_lidar_config_rejects_bad_entries(tmp_path: Path, data: str, error: str) -> None:
    with pytest.raises(ValueError, match=error):
        parse_lidar_configs(write_custom_text(tmp_path, 'lidar_x', data))


def test_hokuyo_rays_follow_the_configured_fov() -> None:
    rays = _rays('hokuyo_ust_540', min_angle=-1.0, max_angle=2.0)
    assert rays.is_2d
    assert rays.azimuth.size == 540
    assert rays.azimuth[0] == pytest.approx(-1.0)
    assert rays.azimuth[-1] == pytest.approx(2.0)

    default = _rays('hokuyo_ust')
    assert default.azimuth[0] == pytest.approx(-math.radians(135))
    assert default.azimuth[-1] == pytest.approx(math.radians(135))


@pytest.mark.parametrize(
    'pattern, kwargs, error',
    [
        ('unknown', {}, 'Unknown pattern'),
        ('hokuyo_ust_0', {}, 'Invalid parameter'),
        ('vlp32', {'min_angle': -1.0}, 'fixed field of view'),
    ],
)
def test_rays_reject_bad_patterns(pattern: str, kwargs: dict, error: str) -> None:
    with pytest.raises(ValueError, match=error):
        _rays(pattern, **kwargs)


def test_parse_imu_config_defaults_and_rate(tmp_path: Path) -> None:
    (cfg,) = parse_imu_configs(write_custom_text(tmp_path, 'imu_imu_0', 'accel=a gyro=g'))
    assert (cfg.name, cfg.topic, cfg.frame_id, cfg.rate_hz) == (
        'imu_0', 'imu_0/imu', 'imu_0', 100.0
    )
    assert (cfg.accel_sensor_name, cfg.gyro_sensor_name) == ('a', 'g')

    with pytest.raises(ValueError, match='rate must be > 0'):
        parse_imu_configs(write_custom_text(tmp_path, 'imu_imu_0', 'accel=a gyro=g rate=-1'))


class FakeLidarWrapper:
    def trace_rays(self, data, azimuth, elevation) -> None:
        pass

    def get_distances(self) -> np.ndarray:
        return np.array([1.0, 2.0], dtype=np.float32)


def test_python_sensors_resume_after_simulation_time_reset() -> None:
    imu = object.__new__(Imu)
    imu.cfg = SimpleNamespace(
        frame_id='imu_frame', accel_covariance=0.0, gyro_covariance=0.0
    )
    imu._accel_adr = 0
    imu._gyro_adr = 3
    imu._timestep = 0.002
    imu._period = 0.02
    imu._next = 10.02
    imu._pending = object()

    lidar = object.__new__(Lidar)
    lidar.cfg = SimpleNamespace(frame='lidar_frame', min_range=0.0, cutoff=10.0)
    lidar._period = 0.1
    lidar._timestep = 0.002
    lidar._next = 10.1
    lidar._pub = object()
    lidar._pending = object()
    lidar.wrapper = FakeLidarWrapper()
    lidar.azimuth = np.array([-0.5, 0.5], dtype=np.float32)
    lidar.elevation = np.zeros(2, dtype=np.float32)
    lidar.is_2d = True

    sensors = (ImuArray(imus=[imu]), LidarArray(node=None, lidars=[lidar]))
    clock = SimulationClock(sim_t0=0.0, wall_t0=0.0, last_sim_time=10.0)
    assert clock.rebase_if_reset(0.0, sensors)
    assert imu._next == pytest.approx(0.02)
    assert lidar._next == 0.0
    assert imu._pending is None
    assert lidar._pending is None

    sim_data = SimpleNamespace(time=0.02, sensordata=np.zeros(6, dtype=np.float64))
    imu.compute(sim_data)
    assert imu._pending is not None

    sim_data.time = 0.0
    lidar.compute(sim_data)
    assert lidar._pending is not None
    assert lidar._pending.time_increment == 0.0
