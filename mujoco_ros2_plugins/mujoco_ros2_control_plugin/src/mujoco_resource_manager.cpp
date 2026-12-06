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

#include "mujoco_ros2_control_plugin/mujoco_resource_manager.hpp"

#include <memory>
#include <mutex>
#include <utility>

#include <hardware_interface/component_parser.hpp>
#include <hardware_interface/types/hardware_component_params.hpp>
#include <rclcpp/logging.hpp>

namespace mujoco_ros2_control_plugin
{
MujocoResourceManager::MujocoResourceManager(const rclcpp::Node::SharedPtr& node, const mjModel* model, mjData* data)
  : hardware_interface::ResourceManager(node->get_node_clock_interface(), node->get_node_logging_interface())
  , model_(model)
  , data_(data)
  , system_loader_("hardware_interface", "hardware_interface::SystemInterface")
{
}

bool MujocoResourceManager::load_and_initialize_components(const hardware_interface::ResourceManagerParams& params)
{
  components_are_loaded_and_initialized_ = true;

  const auto hardware_infos = hardware_interface::parse_control_resources_from_urdf(params.robot_description);

  for (auto hardware_info : hardware_infos)
  {
    if (hardware_info.type != "system")
    {
      RCLCPP_WARN(params.logger, "Skipping '%s': only 'system' hardware is supported (got '%s').",
                  hardware_info.name.c_str(), hardware_info.type.c_str());
      continue;
    }

    // A rw_rate of 0, or one faster than the controller_manager, defaults to the manager's rate.
    hardware_info.rw_rate = (hardware_info.rw_rate == 0 || hardware_info.rw_rate > params.update_rate) ?
                                params.update_rate :
                                hardware_info.rw_rate;

    std::unique_ptr<hardware_interface::SystemInterface> system;
    try
    {
      system.reset(system_loader_.createUnmanagedInstance(hardware_info.hardware_plugin_name));
    }
    catch (const pluginlib::PluginlibException& e)
    {
      RCLCPP_ERROR(params.logger, "Failed to load hardware plugin '%s' for '%s': %s",
                   hardware_info.hardware_plugin_name.c_str(), hardware_info.name.c_str(), e.what());
      components_are_loaded_and_initialized_ = false;
      break;
    }

    // MuJoCo-backed hardware gets the live sim injected; other plugins (e.g. mock_components) load untouched.
    if (auto* mujoco_system = dynamic_cast<MujocoSystemInterface*>(system.get()))
    {
      if (!mujoco_system->init_sim(model_, data_, hardware_info, params.logger))
      {
        RCLCPP_FATAL(params.logger, "Could not initialize hardware '%s' against the MuJoCo model.",
                     hardware_info.name.c_str());
        components_are_loaded_and_initialized_ = false;
        break;
      }
    }

    hardware_interface::HardwareComponentParams component_params;
    component_params.hardware_info = hardware_info;
    component_params.executor = params.executor;
    component_params.clock = params.clock;
    component_params.logger = params.logger;
    component_params.node_namespace = params.node_namespace;

    // Locks guard the base class' interface bookkeeping that import_component populates.
    {
      std::scoped_lock guard(resource_interfaces_lock_, claimed_command_interfaces_lock_);
      import_component(std::move(system), component_params);
    }
  }

  return components_are_loaded_and_initialized_;
}

}  // namespace mujoco_ros2_control_plugin
