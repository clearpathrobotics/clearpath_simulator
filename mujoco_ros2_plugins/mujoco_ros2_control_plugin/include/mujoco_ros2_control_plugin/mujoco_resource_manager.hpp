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

#ifndef MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_RESOURCE_MANAGER_HPP_
#define MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_RESOURCE_MANAGER_HPP_

#include <hardware_interface/resource_manager.hpp>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/node.hpp>

#include <mujoco/mujoco.h>

#include "mujoco_ros2_control_plugin/mujoco_system_interface.hpp"

namespace mujoco_ros2_control_plugin
{
// Loads the URDF's hardware components exactly like the stock ResourceManager,
// but injects the live MuJoCo model/data into every MujocoSystemInterface so it
// drives the running simulation. Other component types are left untouched.
class MujocoResourceManager : public hardware_interface::ResourceManager
{
public:
  MujocoResourceManager(const rclcpp::Node::SharedPtr& node, const mjModel* model, mjData* data);

  bool load_and_initialize_components(const hardware_interface::ResourceManagerParams& params) override;

private:
  const mjModel* model_;
  mjData* data_;
  pluginlib::ClassLoader<hardware_interface::SystemInterface> system_loader_;
};

}  // namespace mujoco_ros2_control_plugin

#endif  // MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_RESOURCE_MANAGER_HPP_
