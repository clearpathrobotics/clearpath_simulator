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

"""Run the Clearpath robot described by <setup_path>/robot.yaml in MuJoCo."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from clearpath_config.clearpath_config import ClearpathConfig
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


WORLDS_DIR = Path(get_package_share_directory('clearpath_mujoco')) / 'worlds'
BOOLEAN = ['true', 'false']

ARGUMENTS = [
    DeclareLaunchArgument(
        'setup_path',
        default_value=[EnvironmentVariable('HOME'), '/clearpath/'],
        description='Clearpath setup path, containing robot.yaml',
    ),
    DeclareLaunchArgument(
        'world',
        default_value='empty',
        choices=sorted(world.stem for world in WORLDS_DIR.glob('*.xml')),
        description='MuJoCo world from clearpath_mujoco/worlds',
    ),
    DeclareLaunchArgument(
        'headless',
        default_value='false',
        choices=BOOLEAN,
        description='Run without the MuJoCo viewer',
    ),
    DeclareLaunchArgument(
        'rviz', default_value='false', choices=BOOLEAN, description='Start RViz'
    ),
    DeclareLaunchArgument(
        'generate',
        default_value='true',
        choices=BOOLEAN,
        description='Regenerate the setup files from robot.yaml',
    ),
    DeclareLaunchArgument('x', default_value='0.0', description='Robot x in the world'),
    DeclareLaunchArgument('y', default_value='0.0', description='Robot y in the world'),
    DeclareLaunchArgument('z', default_value='0.3', description='Robot z in the world'),
    DeclareLaunchArgument('yaw', default_value='0.0', description='Robot yaw in the world'),
]


def generator(package: str, executable: str, setup_path: Path) -> Node:
    """Run one setup file generator on setup_path."""
    return Node(
        package=package,
        executable=executable,
        name=executable,
        output='screen',
        arguments=['-s', str(setup_path)],
    )


def after_success(previous: Node, actions: list) -> RegisterEventHandler:
    """Run actions once previous exits cleanly, otherwise end the launch."""

    def on_exit(event, _context):
        if event.returncode == 0:
            return actions
        return [EmitEvent(event=Shutdown(reason=f'{previous.node_executable} failed'))]

    return RegisterEventHandler(OnProcessExit(target_action=previous, on_exit=on_exit))


def launch_setup(context: LaunchContext) -> list:
    """Generate the setup files, then start the platform, manipulators and MuJoCo."""
    setup_path = Path(LaunchConfiguration('setup_path').perform(context))
    namespace = ClearpathConfig(str(setup_path / 'robot.yaml')).get_namespace()
    world = LaunchConfiguration('world').perform(context)

    sim_arguments = [
        '--namespace',
        namespace,
        '--world-mjcf-path',
        str(WORLDS_DIR / f'{world}.xml'),
        '--output-dir',
        str(setup_path / 'mujoco'),
        '-x',
        LaunchConfiguration('x'),
        '-y',
        LaunchConfiguration('y'),
        '-z',
        LaunchConfiguration('z'),
        '--yaw',
        LaunchConfiguration('yaw'),
    ]
    if LaunchConfiguration('headless').perform(context) == 'true':
        sim_arguments.append('--headless')
    simulator = Node(
        package='clearpath_mujoco',
        executable='sim_startup.py',
        output='screen',
        arguments=sim_arguments,
    )

    robot = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(setup_path / 'platform/launch/platform-service.launch.py')
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(setup_path / 'manipulators/launch/manipulators-service.launch.py')
            )
        ),
        simulator,
        # Closing the viewer or stopping the simulator ends everything that drives it.
        RegisterEventHandler(
            OnProcessExit(
                target_action=simulator,
                on_exit=[EmitEvent(event=Shutdown(reason='MuJoCo simulation stopped'))],
            )
        ),
    ]

    if LaunchConfiguration('generate').perform(context) == 'true':
        steps = [
            generator('clearpath_generator_common', 'generate_description', setup_path),
            generator('clearpath_generator_common', 'generate_semantic_description', setup_path),
            generator('clearpath_generator_mujoco', 'generate_launch', setup_path),
            generator('clearpath_generator_mujoco', 'generate_param', setup_path),
        ]
        actions = [steps[0]]
        actions += [after_success(step, [next_step]) for step, next_step in zip(steps, steps[1:])]
        actions.append(after_success(steps[-1], robot))
    else:
        actions = robot

    if LaunchConfiguration('rviz').perform(context) == 'true':
        viz_share = get_package_share_directory('clearpath_viz')
        view_robot = Path(viz_share, 'launch/view_robot.launch.py')
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(view_robot)),
                launch_arguments=[('namespace', namespace), ('use_sim_time', 'true')],
            )
        )
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(ARGUMENTS + [OpaqueFunction(function=launch_setup)])
