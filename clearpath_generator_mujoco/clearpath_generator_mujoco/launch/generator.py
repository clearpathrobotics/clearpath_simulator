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

"""Launch files for running a Clearpath robot in MuJoCo."""

from pathlib import Path
from typing import override

from clearpath_generator_common.common import LaunchFile
from clearpath_generator_common.launch.generator import LaunchGenerator
from clearpath_generator_common.launch.writer import LaunchWriter


class MujocoLaunchGenerator(LaunchGenerator):
    """Writes the platform and manipulator service launch files; MuJoCo sensors need none."""

    # Platforms whose MuJoCo description publishes the built-in IMU on sensors/imu_0/data_raw
    PLATFORMS_WITH_IMU = ('r100',)

    def __init__(self, setup_path: str = '/etc/clearpath/') -> None:
        """Point the platform launch at MuJoCo, with sim time and arm controllers on."""
        super().__init__(setup_path)
        platform_args = dict(self.platform_launch_file.args)
        platform_args.update(
            use_sim_time='true',
            use_manipulation_controllers='true',
            simulator='mujoco',
        )
        self.platform_launch_file.args = list(platform_args.items())

    @override
    def generate_sensors(self) -> None:
        """Empty because MuJoCo sensors publish to ROS directly from the robot model."""

    @override
    def generate_platform(self) -> None:
        """Write platform-service.launch.py: the platform, plus the IMU filter if it has an IMU."""
        writer = LaunchWriter(self.platform_service_launch_file)
        writer.add_launch_file(self.platform_launch_file)
        if self.platform_model in self.PLATFORMS_WITH_IMU:
            imu_filter_arg = LaunchFile.LaunchArg(
                'imu_filter',
                default_value=str(Path(self.platform_params_path) / 'imu_filter.yaml'),
            )
            writer.add(imu_filter_arg)
            writer.add(LaunchFile.Node(
                package='imu_filter_madgwick',
                executable='imu_filter_madgwick_node',
                name='imu_filter_madgwick',
                namespace=self.namespace,
                parameters=[LaunchFile.Variable('imu_filter')],
                remappings=[
                    ('imu/data_raw', 'sensors/imu_0/data_raw'),
                    ('imu/mag', 'sensors/imu_0/magnetic_field'),
                    ('imu/data', 'sensors/imu_0/data'),
                    ('/tf', 'tf'),
                ],
            ))
        writer.generate_file()

    @override
    def generate_manipulators(self) -> None:
        """Write manipulators-service.launch.py: MoveIt if enabled (arms run in the sim)."""
        writer = LaunchWriter(self.manipulators_service_launch_file)
        if self.clearpath_config.manipulators.moveit.enable:
            writer.add_launch_file(LaunchFile(
                'moveit',
                package=self.pkg_clearpath_manipulators,
                args=[
                    ('namespace', self.namespace),
                    ('robot_urdf', str(Path(self.setup_path) / 'robot.urdf.xacro')),
                    ('robot_srdf', str(Path(self.setup_path) / 'robot.srdf')),
                    ('config_moveit', str(Path(self.manipulators_params_path) / 'moveit.yaml')),
                    ('use_sim_time', 'true'),
                ],
            ))
        writer.generate_file()
