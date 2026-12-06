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

#ifndef MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_ROS2_CONTROL_PLUGIN_HPP_
#define MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_ROS2_CONTROL_PLUGIN_HPP_

#include <memory>
#include <optional>
#include <thread>

#include <std_msgs/msg/string.hpp>

#include "mujoco_plugin_common/plugin_common.hpp"

namespace controller_manager
{
class ControllerManager;
}

namespace mujoco_ros2_control_plugin
{
/// @brief MuJoCo engine plugin that drives a ros2_control controller_manager from the simulation.
/// Owns a node, a spinning executor and the controller_manager (backed by a MujocoResourceManager);
/// compute() ticks read -> update -> write at the controller_manager's update rate.
class MujocoRos2ControlPlugin : public mujoco_plugin_common::RosMujocoPlugin
{
public:
  static constexpr const char* plugin_name = "mujoco.ros2_control";

  /// @brief Factory used by the plugin registrar to construct one instance.
  static mujoco_plugin_common::BaseMujocoPluginUniquePtr createPlugin();

  ~MujocoRos2ControlPlugin() override;

protected:
  bool configure() override;
  void compute() override;
  void reset() override;

private:
  /// @brief Waits for the (transient local) robot description in the plugin's namespace.
  std::optional<std_msgs::msg::String> wait_for_robot_description() const;

  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::shared_ptr<controller_manager::ControllerManager> controller_manager_;
  std::thread executor_thread_;
  rclcpp::Duration control_period_{ 0, 0 };
  rclcpp::Time last_control_time_{ 0, 0, RCL_ROS_TIME };
};

}  // namespace mujoco_ros2_control_plugin

#endif  // MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_ROS2_CONTROL_PLUGIN_HPP_
