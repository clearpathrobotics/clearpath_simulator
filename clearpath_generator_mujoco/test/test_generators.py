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

"""Check the MuJoCo generators write only what MuJoCo needs."""

from pathlib import Path

from clearpath_generator_mujoco.launch.generator import MujocoLaunchGenerator
from clearpath_generator_mujoco.param.generator import MujocoParamGenerator
import pytest
import yaml


def generate(setup_path: Path, moveit: bool) -> None:
    """Write a minimal R100 robot.yaml into setup_path and run both generators on it."""
    config = {
        'serial_number': 'r100-0000',
        'version': 0,
        'system': {'ros2': {'namespace': 'r100_test'}},
        'manipulators': {'moveit': {'enable': moveit}},
    }
    (setup_path / 'robot.yaml').write_text(yaml.safe_dump(config))
    MujocoParamGenerator(str(setup_path)).generate()
    MujocoLaunchGenerator(str(setup_path)).generate()


@pytest.mark.parametrize('moveit', [False, True])
def test_generates_only_mujoco_files(tmp_path: Path, moveit: bool) -> None:
    generate(tmp_path, moveit)

    files = {
        path.relative_to(tmp_path).as_posix() for path in tmp_path.rglob('*') if path.is_file()
    }
    assert 'platform/config/control.yaml' in files
    assert 'platform/launch/platform-service.launch.py' in files
    assert 'manipulators/launch/manipulators-service.launch.py' in files
    assert ('manipulators/config/moveit.yaml' in files) == moveit
    assert not any(file.startswith('sensors/') for file in files)
    assert not any('ros_gz' in (tmp_path / file).read_text() for file in files)


def test_platform_launch_selects_mujoco_and_filters_imu(tmp_path: Path) -> None:
    generate(tmp_path, moveit=False)

    launch = (tmp_path / 'platform/launch/platform-service.launch.py').read_text()
    # The launch writer spreads each argument tuple over several lines
    compact = ''.join(launch.split())
    assert "('simulator','mujoco')" in compact
    assert "('use_sim_time','true')" in compact
    assert 'imu_filter_madgwick_node' in launch


@pytest.mark.parametrize('moveit', [False, True])
def test_manipulators_launch_starts_only_moveit(tmp_path: Path, moveit: bool) -> None:
    generate(tmp_path, moveit)

    launch = (tmp_path / 'manipulators/launch/manipulators-service.launch.py').read_text()
    assert ('moveit.launch.py' in launch) == moveit
    assert 'manipulators.launch.py' not in launch
