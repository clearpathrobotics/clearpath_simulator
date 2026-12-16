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

"""Parameter files for running a Clearpath robot in MuJoCo."""

from typing import override

from clearpath_generator_common.param.generator import ParamGenerator
from clearpath_generator_common.param.manipulators import ManipulatorParam
from clearpath_generator_common.param.platform import PlatformParam


class MujocoParamGenerator(ParamGenerator):
    """Writes platform and MoveIt parameters with sim time on; MuJoCo sensors need none."""

    @override
    def generate_sensors(self) -> None:
        """Empty because MuJoCo sensors are configured in the robot description."""

    @override
    def generate_platform(self) -> None:
        """Write the shared platform parameters (control, EKF, teleop) with sim time on."""
        for param in PlatformParam.PARAMETERS:
            platform_param = PlatformParam(param, self.clearpath_config, self.platform_params_path)
            platform_param.generate_parameters(use_sim_time=True)
            platform_param.generate_parameter_file()

    @override
    def generate_manipulators(self) -> None:
        """Write the MoveIt parameters with sim time on, only when MoveIt is enabled."""
        if not self.clearpath_config.manipulators.moveit.enable:
            return
        moveit = ManipulatorParam(
            ManipulatorParam.MOVEIT, self.clearpath_config, self.manipulators_params_path)
        moveit.generate_parameters(use_sim_time=True)
        moveit.generate_parameter_file()
