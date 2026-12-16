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

#ifndef MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_SYSTEM_INTERFACE_HPP_
#define MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_SYSTEM_INTERFACE_HPP_

#include <mujoco/mujoco.h>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp/logger.hpp>

namespace mujoco_ros2_control_plugin
{
// Contract for any ros2_control hardware driven by a MuJoCo simulation. The
// engine plugin injects the live model/data via init_sim()
// The ResourceManager depends only on this base, so multiple MuJoCo hardware
// implementations can coexist.
class MujocoSystemInterface : public hardware_interface::SystemInterface
{
public:
  // Bind the plugin to the live simulation and validate it against the model. The model is
  // read-only; data is mutated in write(). This runs before on_init(), so the hardware info and
  // a logger are passed in. Returns false if the hardware cannot be matched to the model.
  virtual bool init_sim(const mjModel* model, mjData* data, const hardware_interface::HardwareInfo& hardware_info,
                        const rclcpp::Logger& logger) = 0;
};

}  // namespace mujoco_ros2_control_plugin

#endif  // MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_SYSTEM_INTERFACE_HPP_
