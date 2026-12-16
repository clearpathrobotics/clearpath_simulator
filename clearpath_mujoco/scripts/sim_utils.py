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

"""Shared simulation startup helpers for MuJoCo scripts."""

from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
import time
from typing import Protocol

from ament_index_python.resources import get_resources
import mujoco


# Plugin packages register this resource in the ament index to opt in to loading
PLUGIN_RESOURCE = 'mujoco_engine_plugin'


class SimSensor(Protocol):
    """A sensor that samples before each mj_step and publishes after it."""

    def reset(self, sim_time: float) -> None:
        """Rebase the sensor's schedule after simulation time moves backwards."""

    def compute(self, data: mujoco.MjData) -> None:
        """Sample the sensor if it is due, holding the message until publish()."""

    def publish(self) -> None:
        """Publish the message held by compute(), if any."""


@dataclass
class SimulationClock:
    """Wall/simulation time mapping used to run a MuJoCo model in real time."""

    sim_t0: float
    wall_t0: float
    last_sim_time: float

    @classmethod
    def start(cls, sim_time: float) -> 'SimulationClock':
        """Create a clock mapping anchored at the current simulation time."""
        return cls(sim_t0=sim_time, wall_t0=time.perf_counter(), last_sim_time=sim_time)

    def rebase_if_reset(self, sim_time: float, sensors: Iterable[SimSensor]) -> bool:
        """Rebase time and sensors when simulation time moves backwards."""
        if sim_time >= self.last_sim_time:
            self.last_sim_time = sim_time
            return False
        self.sim_t0 = sim_time
        self.wall_t0 = time.perf_counter()
        self.last_sim_time = sim_time
        for sensor in sensors:
            sensor.reset(sim_time)
        return True


def step_sim(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    sensors: Iterable[SimSensor],
    sim_t0: float,
    wall_t0: float,
    max_backlog: float = 0.1,
) -> None:
    """Step to wall-clock time, running sensor ``compute`` before and ``publish`` after mj_step."""
    target = sim_t0 + (time.perf_counter() - wall_t0)
    deadline = data.time + max_backlog
    while data.time < target and data.time < deadline:
        for sensor in sensors:
            sensor.compute(data)
        mujoco.mj_step(model, data)
        for sensor in sensors:
            sensor.publish()


def throttle_to_realtime(sim_time: float, sim_t0: float, wall_t0: float) -> None:
    """Sleep so wall-clock time tracks simulation time."""
    sleep_for = wall_t0 + (sim_time - sim_t0) - time.perf_counter()
    if sleep_for > 0:
        time.sleep(sleep_for)


def find_engine_plugin_libraries() -> list[str]:
    """
    Absolute paths to the plugin .so files advertised in the ament index.

    Each plugin package registers the ``mujoco_engine_plugin`` resource and
    installs a shared library named ``lib<package>.so`` next to it.
    """
    libraries = []
    for package, prefix in get_resources(PLUGIN_RESOURCE).items():
        library = Path(prefix) / 'lib' / f'lib{package}.so'
        if not library.exists():
            raise FileNotFoundError(
                f"MuJoCo plugin package '{package}' is registered but {library} is missing"
            )
        libraries.append(str(library))
    return libraries


def load_engine_plugin_libraries() -> list[str]:
    """Load all declared MuJoCo engine plugin libraries and return loaded paths."""
    loaded = []
    for plugin_library in find_engine_plugin_libraries():
        mujoco.mj_loadPluginLibrary(plugin_library)
        loaded.append(plugin_library)
    return loaded
