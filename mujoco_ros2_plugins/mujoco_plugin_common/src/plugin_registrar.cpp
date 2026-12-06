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

#include "mujoco_plugin_common/plugin_registrar.hpp"

#include <cxxabi.h>
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <memory>
#include <string>
#include <typeinfo>
#include <unordered_map>
#include <vector>

#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>

#include "rclcpp/rclcpp.hpp"

namespace mujoco_plugin_common
{
namespace detail
{
struct PluginEntry
{
  const char* name;
  PluginFactory factory;
};

// One shared registry per loaded plugin library, mapping each registered plugin's
// slot to how to build and name it
std::unordered_map<int, PluginEntry>& registry()
{
  static std::unordered_map<int, PluginEntry> map;
  return map;
}

int plugin_nstate(const mjModel* /*model*/, int /*instance*/)
{
  return 0;
}

int plugin_init(const mjModel* /*model*/, mjData* data, int instance)
{
  data->plugin_data[instance] = 0;
  return 0;
}

void plugin_destroy(mjData* data, int instance)
{
  delete reinterpret_cast<BaseMujocoPlugin*>(data->plugin_data[instance]);
  data->plugin_data[instance] = 0;
}

// Human-readable name of a thrown exception's dynamic type. typeid gives a mangled
// name on GCC/Clang; __cxa_demangle turns it back into e.g. mujoco_plugin_common::InvalidObjectId.
std::string exception_type_name(const std::exception& e)
{
  int status = 0;
  char* demangled = abi::__cxa_demangle(typeid(e).name(), nullptr, nullptr, &status);
  std::string name = (status == 0 && demangled != nullptr) ? demangled : typeid(e).name();
  std::free(demangled);
  return name;
}

void plugin_compute(const mjModel* model, mjData* data, int instance, int /*capability*/)
{
  // model->plugin[instance] is the plugin's slot (its registered type id).
  const auto it = registry().find(model->plugin[instance]);
  if (it == registry().end())
  {
    RCLCPP_FATAL(rclcpp::get_logger("mujoco_plugin_common"), "no plugin registered for slot %d; aborting simulation.",
                 model->plugin[instance]);
    std::abort();
  }
  const PluginEntry& entry = it->second;

  if (data->plugin_data[instance] == 0)
  {
    // MuJoCo runs a throwaway mjData while compiling the model; its clock never
    // advances, so time <= 0 means "not the real sim" -> don't build the plugin yet.
    if (data->time <= 0.0)
    {
      return;
    }

    // MuJoCo calls us from C, so if we let an exception escape here we just get a segfault
    // with no message. Catch it, log the type and reason, then abort cleanly.
    try
    {
      std::unique_ptr<BaseMujocoPlugin> plugin = entry.factory();
      if (!plugin->mujoco_initialize(model, data, instance, entry.name))
      {
        RCLCPP_FATAL(rclcpp::get_logger(entry.name), "Failed to configure; aborting simulation.");
        std::abort();
      }
      data->plugin_data[instance] = reinterpret_cast<uintptr_t>(plugin.release());
    }
    catch (const std::exception& e)
    {
      RCLCPP_FATAL(rclcpp::get_logger(entry.name), "%s while creating plugin: %s; aborting simulation.",
                   exception_type_name(e).c_str(), e.what());
      std::abort();
    }
  }

  // Same C boundary as above: catch, log, and abort instead of segfaulting.
  try
  {
    reinterpret_cast<BaseMujocoPlugin*>(data->plugin_data[instance])->mujoco_compute(model, data);
  }
  catch (const std::exception& e)
  {
    RCLCPP_FATAL(rclcpp::get_logger(entry.name), "%s during compute: %s; aborting simulation.",
                 exception_type_name(e).c_str(), e.what());
    std::abort();
  }
}

void plugin_reset(const mjModel* /*model*/, mjtNum* /*plugin_state*/, void* plugin_data, int /*instance*/)
{
  // plugin_data is 0 until the first real step builds the plugin object.
  if (plugin_data != nullptr)
  {
    static_cast<BaseMujocoPlugin*>(plugin_data)->reset();
  }
}

void register_plugin(const char* name, const std::vector<std::string>& config_keys, PluginFactory factory)
{
  // mjp_registerPlugin copies the name and key strings, so these pointers only need to outlive the call.
  std::vector<const char*> attributes(config_keys.size());
  std::transform(config_keys.begin(), config_keys.end(), attributes.begin(),
                 [](const std::string& key) { return key.c_str(); });

  mjpPlugin spec;
  mjp_defaultPlugin(&spec);
  spec.name = name;
  spec.attributes = attributes.data();  // the <config> keys this plugin accepts in the XML
  spec.nattribute = static_cast<int>(attributes.size());
  spec.capabilityflags |= mjPLUGIN_PASSIVE;  // runs in the passive force phase (no actuation)
  spec.nstate = plugin_nstate;
  spec.init = plugin_init;
  spec.destroy = plugin_destroy;
  spec.reset = plugin_reset;
  spec.compute = plugin_compute;

  // The slot is a global type id, later echoed per instance as model->plugin[instance].
  // No need to check if this name is already registered as MuJoCo already rejects a
  // duplicate name (mju_error at load time).
  const int slot = mjp_registerPlugin(&spec);
  registry()[slot] = { name, factory };
}
}  // namespace detail

}  // namespace mujoco_plugin_common
