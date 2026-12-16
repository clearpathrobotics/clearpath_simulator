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

#include "mujoco_ros2_control_plugin/mujoco_ros2_control_plugin.hpp"

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>
#include <controller_manager/controller_manager.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <std_msgs/msg/string.hpp>

#include "mujoco_plugin_common/plugin_common.hpp"
#include "mujoco_plugin_common/plugin_registrar.hpp"
#include "mujoco_ros2_control_plugin/mujoco_resource_manager.hpp"

namespace mujoco_ros2_control_plugin
{
namespace
{
constexpr std::chrono::seconds robot_description_timeout{ 30 };
}  // namespace

mujoco_plugin_common::BaseMujocoPluginUniquePtr MujocoRos2ControlPlugin::createPlugin()
{
  return std::make_unique<MujocoRos2ControlPlugin>();
}

MujocoRos2ControlPlugin::~MujocoRos2ControlPlugin()
{
  if (executor_)
  {
    executor_->cancel();
  }
  if (executor_thread_.joinable())
  {
    executor_thread_.join();
  }
}

bool MujocoRos2ControlPlugin::configure()
{
  rclcpp::NodeOptions node_options;
  node_options.append_parameter_override("use_sim_time", true);
  init_node("mujoco_ros2_control", node_options);

  std::string params_uri;
  if (!get_config("parameters", params_uri, ParamRequired))
  {
    return false;
  }
  const std::optional<std::string> params_path = mujoco_plugin_common::resolve_package_path(params_uri);
  if (!params_path)
  {
    RCLCPP_ERROR(logger(), "mujoco_ros2_control: controllers file '%s' could not be found.", params_uri.c_str());
    return false;
  }

  // Before the node joins the executor, which would otherwise take the message first.
  const std::optional<std_msgs::msg::String> robot_description = wait_for_robot_description();
  if (!robot_description)
  {
    RCLCPP_ERROR(logger(), "mujoco_ros2_control: no robot description on '%s/robot_description' within %llds.",
                 node_->get_namespace(), static_cast<long long>(robot_description_timeout.count()));
    return false;
  }

  executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>();
  executor_->add_node(node_);
  executor_thread_ = std::thread([this]() { executor_->spin(); });

  std::vector<std::string> cm_arguments = { "--ros-args", "--params-file", *params_path, "-p", "use_sim_time:=true" };
  // The controller_manager forwards its remappings to every controller it loads.
  const std::vector<std::string> remaps = remap_arguments();
  cm_arguments.insert(cm_arguments.end(), remaps.begin(), remaps.end());

  rclcpp::NodeOptions cm_options = controller_manager::get_cm_node_options();
  cm_options.arguments(cm_arguments);

  // The resource manager injects the live MuJoCo model/data into the URDF's hardware.
  auto resource_manager = std::make_unique<MujocoResourceManager>(node_, mujoco_.model(), mujoco_.data_mutable());

  controller_manager_ = std::make_shared<controller_manager::ControllerManager>(
      std::move(resource_manager), executor_, "controller_manager", node_->get_namespace(), cm_options);

  // Load and activate the hardware here, between steps on the simulation thread, so it may set the
  // initial MuJoCo state. Like gz_ros2_control, the simulation waits until this is done.
  controller_manager_->robot_description_callback(*robot_description);
  if (!controller_manager_->is_resource_manager_initialized())
  {
    RCLCPP_ERROR(logger(), "mujoco_ros2_control: could not load the hardware from the robot description.");
    return false;
  }
  executor_->add_node(controller_manager_);

  const unsigned int update_rate = controller_manager_->get_update_rate();
  control_period_ = rclcpp::Duration::from_seconds(update_rate > 0 ? 1.0 / update_rate : 0.0);
  last_control_time_ = stamp();

  RCLCPP_INFO(logger(), "mujoco_ros2_control ready (update rate %u Hz).", update_rate);
  return true;
}

std::optional<std_msgs::msg::String> MujocoRos2ControlPlugin::wait_for_robot_description() const
{
  // Transient local like robot_state_publisher, so a description published before we start is received.
  std_msgs::msg::String robot_description;
  if (!rclcpp::wait_for_message(robot_description, node_, "robot_description", robot_description_timeout,
                                rclcpp::QoS(1).transient_local()))
  {
    return std::nullopt;
  }
  return robot_description;
}

void MujocoRos2ControlPlugin::compute()
{
  const rclcpp::Time now = stamp();

  // Throttle to the configured update rate, but hand the controllers the actual elapsed sim time
  const rclcpp::Duration period = now - last_control_time_;
  if (period < control_period_)
  {
    return;
  }
  // Advance on a fixed grid so a late step doesn't delay every update after it; resync if far behind.
  last_control_time_ += control_period_;
  if (now - last_control_time_ >= control_period_)
  {
    last_control_time_ = now;
  }

  controller_manager_->read(now, period);
  controller_manager_->update(now, period);
  controller_manager_->write(now, period);
}

void MujocoRos2ControlPlugin::reset()
{
  RosMujocoPlugin::reset();
  last_control_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

mjPLUGIN_LIB_INIT(mujoco_ros2_control)
{
  // MJCF <config key="parameters" value="..."/>: path to the controllers config file.
  mujoco_plugin_common::registerPlugin<MujocoRos2ControlPlugin>({ "parameters" });
}

}  // namespace mujoco_ros2_control_plugin
