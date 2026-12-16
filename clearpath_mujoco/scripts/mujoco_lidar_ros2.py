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
Minimal library: build ray-traced LiDARs from a MuJoCo XML and publish ROS2 messages.

Single-plane (2D) scanners such as the Hokuyo publish `sensor_msgs/LaserScan`;
multi-plane (3D) scanners such as the Ouster/Velodyne publish
`sensor_msgs/PointCloud2`. The dimensionality is inferred from the scan pattern
(a 2D LiDAR keeps every ray at a single elevation).

LiDARs are declared in the MJCF via <custom><text> entries named "lidar*":

    <custom>
      <text name="lidar_front"
            data="site=ouster_front pattern=os128 backend=warp
                  topic=/ouster_front/points frame=ouster_front rate=10 publish=true cutoff=100"/>
    </custom>

data keys (all but `site` and `pattern` are optional):
    site     MuJoCo site the LiDAR is mounted on            (required)
    pattern  scan pattern: os128 | vlp32 | hdl64            (required)
             also: hokuyo_ust | hokuyo_ust_<num> | os128_<horiz>
    backend  ray-tracing backend: cpu | taichi | jax | warp (default: warp)
    topic    output topic, relative to the node namespace   (default: <site>/scan for 2D,
                                                             <site>/points for 3D)
    frame    scan / point cloud frame id                    (default: <site>)
    rate     publish rate in Hz, > 0                        (default: 10)
    publish  publish to ROS2: true | false                  (default: true)
    cutoff   max ray distance in meters                     (default: 100)
    min_angle, max_angle  scan limits in rad, hokuyo_ust only (default: -/+135 degrees)
    min_range             LaserScan range_min in meters     (default: 0)

Usage from a script:

    lidars = LidarArray.from_xml(model, xml_path, node)
    ...
    lidars.update(data)   # trace + publish, each LiDAR at its own rate
"""

from dataclasses import dataclass, field
from enum import StrEnum
import math
import xml.etree.ElementTree as ET

from builtin_interfaces.msg import Time as TimeMsg
import mujoco
from mujoco_lidar import generate_HDL64, generate_os128, generate_vlp32, MjLidarWrapper
import numpy as np
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time as RosTime
from sensor_msgs.msg import LaserScan, PointCloud2, PointField


__all__ = ['Lidar', 'LidarArray', 'LidarConfig', 'RayBackend']


class RayBackend(StrEnum):
    """Ray-tracing backends supported by mujoco_lidar."""

    CPU = 'cpu'
    TAICHI = 'taichi'
    JAX = 'jax'
    WARP = 'warp'


def generate_hokuyo_ust(
    num_samples: int = 720,
    min_angle: float = -math.radians(135),
    max_angle: float = math.radians(135),
) -> tuple[np.ndarray, np.ndarray]:
    """Hokuyo UST 2D LiDAR: num_samples from min_angle to max_angle (default 270° FOV)."""
    azimuth = np.linspace(min_angle, max_angle, num_samples, dtype=np.float32)
    elevation = np.zeros(num_samples, dtype=np.float32)
    return azimuth, elevation


def generate_os128_custom(horiz_resolution: int = 2048) -> tuple[np.ndarray, np.ndarray]:
    """Ouster OS128 with custom horizontal resolution."""
    azimuth_base, elevation_base = generate_os128()
    num_vertical = 128
    num_horizontal_base = azimuth_base.size // num_vertical
    is_horiz_major = np.unique(elevation_base[:num_vertical]).size > 1

    if is_horiz_major:
        azimuth_row = azimuth_base[::num_vertical]
        elevation_col = elevation_base[:num_vertical]
    else:
        azimuth_row = azimuth_base[:num_horizontal_base]
        elevation_col = elevation_base[::num_horizontal_base]

    step = azimuth_row[1] - azimuth_row[0]
    azimuth_row_custom = azimuth_row[0] + (
        step * num_horizontal_base / horiz_resolution
    ) * np.arange(horiz_resolution)

    if is_horiz_major:
        azimuth = np.repeat(azimuth_row_custom, num_vertical)
        elevation = np.tile(elevation_col, horiz_resolution)
    else:
        azimuth = np.tile(azimuth_row_custom, num_vertical)
        elevation = np.repeat(elevation_col, horiz_resolution)

    return np.ascontiguousarray(azimuth, dtype=np.float32), np.ascontiguousarray(
        elevation, dtype=np.float32
    )


_PATTERNS = {
    'os128': generate_os128_custom,
    'vlp32': generate_vlp32,
    'hdl64': generate_HDL64,
    'hokuyo_ust': generate_hokuyo_ust,
}


@dataclass
class LidarRays:
    """Ray directions for a LiDAR."""

    azimuth: np.ndarray  # horizontal angle around the sensor's vertical axis, per ray [rad]
    elevation: np.ndarray  # vertical angle from the sensor's horizontal plane, per ray [rad]
    is_2d: bool  # single elevation plane


@dataclass
class LidarConfig:
    """One LiDAR declaration parsed from the MJCF <custom> section."""

    site: str
    pattern: str
    ray_backend: RayBackend = RayBackend.WARP
    topic: str | None = None
    frame: str | None = None
    rate: float = 10.0
    publish: bool = True
    cutoff: float = 100.0
    bodyexclude: str | None = None  # body whose geoms the LiDAR ignores (e.g. its own link)
    geomgroup: str | None = None  # comma-separated 6-bool mask over geom groups 0-5
    min_angle: float | None = None
    max_angle: float | None = None
    min_range: float = 0.0

    def __post_init__(self) -> None:
        self.frame = self.frame or self.site


def parse_lidar_configs(xml_path: str) -> list[LidarConfig]:
    """Read every <custom><text name="lidar*"> entry into a LidarConfig."""
    root = ET.parse(xml_path).getroot()
    configs: list[LidarConfig] = []
    for text in root.findall('./custom/text'):
        name = text.get('name') or ''
        if not name.startswith('lidar'):
            continue
        tokens = text.get('data', '').split()
        bad = [tok for tok in tokens if '=' not in tok]
        if bad:
            raise ValueError(f"LiDAR '{name}': malformed data token(s) {bad}, expected key=value")
        kv = dict(tok.split('=', 1) for tok in tokens)
        missing = {'site', 'pattern'} - kv.keys()
        if missing:
            raise ValueError(f"LiDAR '{name}': missing required data key(s) {sorted(missing)}")
        rate = float(kv.get('rate', 10.0))
        if rate <= 0.0:
            raise ValueError(f"LiDAR '{name}': rate must be > 0 Hz, got {rate}")
        valid_backends = [ray_backend.value for ray_backend in RayBackend]
        backend = kv.get('backend', RayBackend.WARP.value)
        if backend not in valid_backends:
            raise ValueError(
                f"LiDAR '{name}': unknown backend '{backend}', expected one of {valid_backends}"
            )
        configs.append(
            LidarConfig(
                site=kv['site'],
                pattern=kv['pattern'],
                ray_backend=RayBackend(backend),
                topic=kv.get('topic'),
                frame=kv.get('frame'),
                rate=rate,
                publish=kv.get('publish', 'true').lower() == 'true',
                cutoff=float(kv.get('cutoff', 100.0)),
                bodyexclude=kv.get('bodyexclude'),
                geomgroup=kv.get('geomgroup'),
                min_angle=float(kv['min_angle']) if 'min_angle' in kv else None,
                max_angle=float(kv['max_angle']) if 'max_angle' in kv else None,
                min_range=float(kv.get('min_range', 0.0)),
            )
        )
    return configs


def _rays(
    pattern: str, min_angle: float | None = None, max_angle: float | None = None
) -> LidarRays:
    base, _, param = pattern.rpartition('_')
    if pattern in _PATTERNS:
        base, param = pattern, ''
    elif base not in _PATTERNS or not param.isdigit():
        raise ValueError(
            f"Unknown pattern '{pattern}'. Choose from {list(_PATTERNS)} or pattern_<num>"
        )
    args = [int(param)] if param else []
    if args and args[0] < 1:
        raise ValueError(f"Invalid parameter for '{base}': {args[0]}")
    fov = {k: v for k, v in (('min_angle', min_angle), ('max_angle', max_angle)) if v is not None}
    if fov and base != 'hokuyo_ust':
        raise ValueError(
            f"Pattern '{pattern}' has a fixed field of view; drop min_angle/max_angle"
        )
    azimuth, elevation = _PATTERNS[base](*args, **fov)

    # A 2D LiDAR keeps every ray in a single horizontal plane (constant elevation).
    is_2d = bool(np.allclose(elevation, elevation[0]))
    return LidarRays(azimuth=azimuth, elevation=elevation, is_2d=is_2d)


def _to_pointcloud2(points: np.ndarray, frame_id: str, stamp: TimeMsg) -> PointCloud2:
    """Pack an (N, 3) float32 array into a PointCloud2 message."""
    points = np.ascontiguousarray(points, dtype=np.float32)
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = points.shape[0]
    msg.fields = [
        PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, n in enumerate(('x', 'y', 'z'))
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * points.shape[0]
    msg.is_dense = True
    msg.data = points.tobytes()
    return msg


def _to_laserscan(
    azimuth: np.ndarray,
    distances: np.ndarray,
    frame_id: str,
    stamp: TimeMsg,
    range_min: float,
    range_max: float,
    scan_time: float,
) -> LaserScan:
    """Pack per-ray distances of a single-plane LiDAR into a LaserScan message."""
    distances = np.asarray(distances, dtype=np.float32)
    # Missed rays are returned as -1.0; LaserScan expects out-of-range as +inf.
    ranges = np.where(distances < 0.0, np.inf, distances).astype(np.float32)
    n = int(azimuth.size)
    msg = LaserScan()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.angle_min = float(azimuth[0])
    msg.angle_max = float(azimuth[-1])
    msg.angle_increment = float((azimuth[-1] - azimuth[0]) / (n - 1)) if n > 1 else 0.0
    # Every ray is traced at the same instant, so there is no sweep to de-skew.
    msg.time_increment = 0.0
    msg.scan_time = float(scan_time)
    msg.range_min = float(range_min)
    msg.range_max = float(range_max)
    msg.ranges = ranges.tolist()
    return msg


class Lidar:
    """A single ray-traced LiDAR that publishes a scan or cloud at a fixed rate."""

    def __init__(self, model: mujoco.MjModel, cfg: LidarConfig, node: Node) -> None:
        self.cfg = cfg
        args: dict[str, int | np.ndarray] = {}
        if cfg.bodyexclude:
            body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, cfg.bodyexclude)
            if body_id < 0:
                raise ValueError(
                    f"LiDAR '{cfg.site}': bodyexclude body '{cfg.bodyexclude}' not found"
                )
            args['bodyexclude'] = body_id
        if cfg.geomgroup:
            args['geomgroup'] = np.array([int(v) for v in cfg.geomgroup.split(',')], dtype=bool)
        self.wrapper = MjLidarWrapper(
            model,
            site_name=cfg.site,
            backend=cfg.ray_backend.value,
            cutoff_dist=cfg.cutoff,
            args=args,
        )
        rays = _rays(cfg.pattern, cfg.min_angle, cfg.max_angle)
        self.azimuth = rays.azimuth
        self.elevation = rays.elevation
        self.is_2d = rays.is_2d
        self._period = 1.0 / cfg.rate
        self._timestep = model.opt.timestep
        self._next = 0.0
        self._pub: Publisher | None = None
        self._pending: LaserScan | PointCloud2 | None = None
        if cfg.publish:
            # Use sensor-data QoS for high-rate scans / large point clouds.
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            if self.is_2d:
                topic = cfg.topic or f'{cfg.site}/scan'
                self._pub = node.create_publisher(LaserScan, topic, qos)
            else:
                topic = cfg.topic or f'{cfg.site}/points'
                self._pub = node.create_publisher(PointCloud2, topic, qos)

    def reset(self, sim_time: float) -> None:
        """Restart this LiDAR's schedule and discard any message from the old timeline."""
        self._next = sim_time
        self._pending = None

    def compute(self, data: mujoco.MjData) -> None:
        # Trace and stamp before mj_step; hold the message until publish().
        if self._pub is None or data.time < self._next - 0.5 * self._timestep:
            return
        # Advance on a fixed grid so float error in data.time cannot stretch the period.
        self._next += self._period
        if self._next <= data.time:
            self._next = data.time + self._period
        stamp = RosTime(nanoseconds=round(data.time * 1e9)).to_msg()
        self.wrapper.trace_rays(data, self.azimuth, self.elevation)
        if self.is_2d:
            distances = self.wrapper.get_distances()
            self._pending = _to_laserscan(
                self.azimuth,
                distances,
                self.cfg.frame,
                stamp,
                self.cfg.min_range,
                self.cfg.cutoff,
                self._period,
            )
        else:
            points = self.wrapper.get_hit_points()
            self._pending = _to_pointcloud2(points, self.cfg.frame, stamp)

    def publish(self) -> None:
        # Publish after mj_step so the matching odom TF is already on the wire.
        if self._pending is None:
            return
        self._pub.publish(self._pending)
        self._pending = None


@dataclass
class LidarArray:
    """All LiDARs declared in a robot XML, driven together each sim step."""

    node: Node
    lidars: list[Lidar] = field(default_factory=list)

    @classmethod
    def from_xml(cls, model: mujoco.MjModel, xml_path: str, node: Node) -> 'LidarArray':
        arr = cls(node=node)
        arr.lidars = [Lidar(model, cfg, node) for cfg in parse_lidar_configs(xml_path)]
        node.get_logger().info(f'Loaded {len(arr.lidars)} LiDAR(s) from {xml_path}')
        return arr

    def compute(self, data: mujoco.MjData) -> None:
        for lidar in self.lidars:
            lidar.compute(data)

    def publish(self) -> None:
        for lidar in self.lidars:
            lidar.publish()

    def reset(self, sim_time: float) -> None:
        """Rebase every LiDAR after simulation time moves backwards."""
        for lidar in self.lidars:
            lidar.reset(sim_time)
