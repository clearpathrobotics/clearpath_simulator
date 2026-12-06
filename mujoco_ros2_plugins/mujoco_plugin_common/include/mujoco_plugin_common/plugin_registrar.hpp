// Software License Agreement (BSD)
//
// @author    Ahmed Hamouda <ahmed.hamouda@rockwellautomation.com>
// @copyright (c) 2026, Rockwell Automation Technologies, Inc., All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * Neither the name of Rockwell Automation Technologies nor the names of its contributors
//   may be used to endorse or promote products derived from this software
//   without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef MUJOCO_PLUGIN_COMMON__PLUGIN_REGISTRAR_HPP_
#define MUJOCO_PLUGIN_COMMON__PLUGIN_REGISTRAR_HPP_

#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include "mujoco_plugin_common/plugin_common.hpp"

namespace mujoco_plugin_common
{

/// @brief Constructs one plugin object; the registrar configures it via initialize() afterward.
using PluginFactory = BaseMujocoPluginUniquePtr (*)();

namespace detail
{
/// @brief MuJoCo asks how many mjtNum state values the plugin stores in mjData; we keep none.
int plugin_nstate(const mjModel* model, int instance);

/// @brief plugin_data[instance] is one uintptr_t of per-instance scratch storage we own;
/// 0 marks "object not built yet".
int plugin_init(const mjModel* model, mjData* data, int instance);

/// @brief Destroys the plugin object owned by plugin_data[instance].
void plugin_destroy(mjData* data, int instance);

/// @brief Builds the plugin on the first real simulation step, then runs its per-step compute.
void plugin_compute(const mjModel* model, mjData* data, int instance, int capability);

/// @brief Lets the plugin object re-anchor its timers when mjData is reset.
void plugin_reset(const mjModel* model, mjtNum* plugin_state, void* plugin_data, int instance);

/// @brief Registers a passive plugin type with MuJoCo.
void register_plugin(const char* name, const std::vector<std::string>& config_keys, PluginFactory factory);
}  // namespace detail

/// @brief Registers Plugin as a passive MuJoCo plugin that accepts the given <config> keys.
/// Call once from the plugin's mjPLUGIN_LIB_INIT. ROS plugins also accept RosMujocoPlugin::ros_config_keys.
template <typename Plugin>
void registerPlugin(std::vector<std::string> config_keys)
{
  if constexpr (std::is_base_of_v<RosMujocoPlugin, Plugin>)
  {
    config_keys.insert(config_keys.end(), RosMujocoPlugin::ros_config_keys.begin(),
                       RosMujocoPlugin::ros_config_keys.end());
  }
  detail::register_plugin(Plugin::plugin_name, config_keys, &Plugin::createPlugin);
}

}  // namespace mujoco_plugin_common

#endif  // MUJOCO_PLUGIN_COMMON__PLUGIN_REGISTRAR_HPP_
