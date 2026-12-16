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

# Provides mujoco::mujoco from the MuJoCo CMake package (e.g. conda-forge libmujoco),
# falling back to the library bundled in the mujoco pip wheel.
find_package(mujoco CONFIG QUIET)
if(NOT TARGET mujoco::mujoco)
  execute_process(
    COMMAND python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
    OUTPUT_VARIABLE _mujoco_wheel_root
    OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _mujoco_lookup)
  if(NOT _mujoco_lookup EQUAL 0)
    message(FATAL_ERROR "MuJoCo not found: install the MuJoCo CMake package (libmujoco) or the mujoco Python wheel")
  endif()
  file(GLOB _mujoco_wheel_library "${_mujoco_wheel_root}/libmujoco.so.*")
  list(GET _mujoco_wheel_library 0 _mujoco_wheel_library)
  add_library(mujoco::mujoco SHARED IMPORTED)
  set_target_properties(mujoco::mujoco PROPERTIES
    IMPORTED_LOCATION "${_mujoco_wheel_library}"
    INTERFACE_INCLUDE_DIRECTORIES "${_mujoco_wheel_root}/include"
    # The wheel directory is not on the loader path, so consumers need it as an rpath.
    INTERFACE_LINK_OPTIONS "-Wl,-rpath,${_mujoco_wheel_root}")
endif()
