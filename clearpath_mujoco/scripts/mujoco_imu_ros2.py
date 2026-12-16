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
Publish sensor_msgs/Imu from MuJoCo accelerometer + gyro sensors.

urdf_to_mjcf expands every <sensor type="imu"> into native accelerometer/gyro
sensors plus a <custom><text> entry named "imu_*" that configures this node:

    <custom>
      <text name="imu_front_ouster_imu"
            data="accel=front_ouster_imu_accel gyro=front_ouster_imu_gyro
                  topic=front_ouster/imu frame=front_ouster_imu rate=100"/>
    </custom>

data keys (all but `accel` and `gyro` are optional):
    accel      MuJoCo accelerometer sensor name                (required)
    gyro       MuJoCo gyro sensor name                         (required)
    topic      output topic, relative to the node namespace    (default: <name>/imu)
    frame      frame id                                        (default: <name>)
    rate       publish rate in Hz, sim time                    (default: 100)
    accel_cov  linear_acceleration covariance diagonal         (default: 0)
    gyro_cov   angular_velocity covariance diagonal            (default: 0)

No orientation is estimated: it is identity with orientation_covariance -1,
as REP-145 prescribes for IMUs without one (and as the Ouster driver does).
"""

from dataclasses import dataclass, field
import xml.etree.ElementTree as ET

import mujoco
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time as RosTime
from sensor_msgs.msg import Imu as ImuMsg


__all__ = ['Imu', 'ImuArray', 'ImuConfig']

PREFIX = 'imu_'


@dataclass
class ImuConfig:
    """One IMU declaration parsed from the MJCF <custom> section."""

    name: str
    accel_sensor_name: str
    gyro_sensor_name: str
    topic: str
    frame_id: str
    rate_hz: float = 100.0
    accel_covariance: float = 0.0
    gyro_covariance: float = 0.0


def parse_imu_configs(xml_path: str) -> list[ImuConfig]:
    """Read every <custom><text name="imu_*"> entry into an ImuConfig."""
    root = ET.parse(xml_path).getroot()
    configs: list[ImuConfig] = []
    for text in root.findall('./custom/text'):
        name = text.get('name') or ''
        if not name.startswith(PREFIX):
            continue
        tokens = text.get('data', '').split()
        bad = [tok for tok in tokens if '=' not in tok]
        if bad:
            raise ValueError(f"IMU '{name}': malformed data token(s) {bad}, expected key=value")
        kv = dict(tok.split('=', 1) for tok in tokens)
        missing = {'accel', 'gyro'} - kv.keys()
        if missing:
            raise ValueError(f"IMU '{name}': missing required data key(s) {sorted(missing)}")
        imu_name = name.removeprefix(PREFIX)
        rate = float(kv.get('rate', 100.0))
        if rate <= 0.0:
            raise ValueError(f"IMU '{name}': rate must be > 0 Hz, got {rate}")
        configs.append(
            ImuConfig(
                name=imu_name,
                accel_sensor_name=kv['accel'],
                gyro_sensor_name=kv['gyro'],
                topic=kv.get('topic', f'{imu_name}/imu'),
                frame_id=kv.get('frame', imu_name),
                rate_hz=rate,
                accel_covariance=float(kv.get('accel_cov', 0.0)),
                gyro_covariance=float(kv.get('gyro_cov', 0.0)),
            )
        )
    return configs


def _sensor_adr(model: mujoco.MjModel, name: str) -> int:
    sensor_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, name)
    if sensor_id < 0:
        raise ValueError(f"IMU sensor '{name}' not found in the model")
    return int(model.sensor_adr[sensor_id])


def _diagonal(value: float) -> list[float]:
    return [value, 0.0, 0.0, 0.0, value, 0.0, 0.0, 0.0, value]


class Imu:
    """A single IMU that publishes at a fixed sim-time rate."""

    def __init__(self, model: mujoco.MjModel, cfg: ImuConfig, node: Node) -> None:
        self.cfg = cfg
        self._accel_adr = _sensor_adr(model, cfg.accel_sensor_name)
        self._gyro_adr = _sensor_adr(model, cfg.gyro_sensor_name)
        self._timestep = model.opt.timestep
        self._period = 1.0 / cfg.rate_hz
        # Start one period in: before the first mj_step there are no sensor readings.
        self._next = self._period
        self._pending: ImuMsg | None = None
        self._pub = node.create_publisher(ImuMsg, cfg.topic, qos_profile_sensor_data)

    def reset(self, sim_time: float) -> None:
        """Restart this IMU's schedule and discard any message from the old timeline."""
        self._next = sim_time + self._period
        self._pending = None

    def compute(self, data: mujoco.MjData) -> None:
        if data.time < self._next - 0.5 * self._timestep:
            return
        # Advance on a fixed grid so float error in data.time cannot stretch the period.
        self._next += self._period
        if self._next <= data.time:
            self._next = data.time + self._period

        # sensordata was evaluated by the previous mj_step, one timestep before data.time.
        stamp = RosTime(nanoseconds=int((data.time - self._timestep) * 1e9)).to_msg()
        accel = data.sensordata[self._accel_adr:self._accel_adr + 3]
        gyro = data.sensordata[self._gyro_adr:self._gyro_adr + 3]

        msg = ImuMsg()
        msg.header.stamp = stamp
        msg.header.frame_id = self.cfg.frame_id
        msg.orientation.w = 1.0
        msg.orientation_covariance = [-1.0] * 9
        msg.linear_acceleration.x = float(accel[0])
        msg.linear_acceleration.y = float(accel[1])
        msg.linear_acceleration.z = float(accel[2])
        msg.linear_acceleration_covariance = _diagonal(self.cfg.accel_covariance)
        msg.angular_velocity.x = float(gyro[0])
        msg.angular_velocity.y = float(gyro[1])
        msg.angular_velocity.z = float(gyro[2])
        msg.angular_velocity_covariance = _diagonal(self.cfg.gyro_covariance)
        self._pending = msg

    def publish(self) -> None:
        if self._pending is None:
            return
        self._pub.publish(self._pending)
        self._pending = None


@dataclass
class ImuArray:
    """All IMUs declared in a scene XML, driven together each sim step."""

    imus: list[Imu] = field(default_factory=list)

    @classmethod
    def from_xml(cls, model: mujoco.MjModel, xml_path: str, node: Node) -> 'ImuArray':
        arr = cls(imus=[Imu(model, cfg, node) for cfg in parse_imu_configs(xml_path)])
        node.get_logger().info(f'Loaded {len(arr.imus)} IMU(s) from {xml_path}')
        return arr

    def compute(self, data: mujoco.MjData) -> None:
        for imu in self.imus:
            imu.compute(data)

    def publish(self) -> None:
        for imu in self.imus:
            imu.publish()

    def reset(self, sim_time: float) -> None:
        """Rebase every IMU after simulation time moves backwards."""
        for imu in self.imus:
            imu.reset(sim_time)
