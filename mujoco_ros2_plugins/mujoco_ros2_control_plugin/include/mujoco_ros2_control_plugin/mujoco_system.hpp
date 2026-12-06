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

#ifndef MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_SYSTEM_HPP_
#define MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_SYSTEM_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include <mujoco/mujoco.h>

#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/types/hardware_interface_return_values.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "mujoco_plugin_common/mujoco_handle.hpp"
#include "mujoco_ros2_control_plugin/mujoco_system_interface.hpp"

namespace mujoco_ros2_control_plugin
{
// ros2_control hardware that reads state from, and writes commands into, a
// MuJoCo model/data owned by the engine plugin. The engine plugin injects the
// live model/data via init_sim() before on_init().
class MujocoSystem : public MujocoSystemInterface
{
public:
  bool init_sim(const mjModel* model, mjData* data, const hardware_interface::HardwareInfo& hardware_info,
                const rclcpp::Logger& logger) override;

  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

  hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;

  hardware_interface::return_type write(const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
  // A joint bound to its MuJoCo index, plus the actuator that receives its
  // command (absent when the joint is state-only).
  struct Joint
  {
    std::string name;
    std::size_t id{};
    std::optional<std::size_t> actuator;
    bool has_position_state{ false };
    bool has_velocity_state{ false };
    bool has_effort_state{ false };
    std::optional<std::string> command_interface;
    // From the URDF state interfaces' initial_value parameter.
    std::optional<double> initial_position;
    std::optional<double> initial_velocity;
    std::string position_state_key;
    std::string velocity_state_key;
    std::string effort_state_key;
    std::string command_key;
  };

  // One declared sensor state interface mapped to its MuJoCo sensor id and the
  // axis within that sensor's reading (e.g. "imu/orientation.x" -> id, axis 1).
  struct SensorReading
  {
    std::string interface;
    std::size_t sensor_id{};
    std::size_t axis{};
  };

  // Resolve the URDF joints/sensors against the MuJoCo model. Each returns
  // false (after logging every problem it finds) if anything is unresolved.
  bool configure_joints(const hardware_interface::HardwareInfo& hardware_info);
  bool configure_sensors(const hardware_interface::HardwareInfo& hardware_info);

  rclcpp::Logger logger_{ rclcpp::get_logger("MujocoSystem") };
  mujoco_plugin_common::MujocoHandle mujoco_;
  std::vector<Joint> joints_;
  std::vector<SensorReading> sensor_readings_;
};

}  // namespace mujoco_ros2_control_plugin

#endif  // MUJOCO_ROS2_CONTROL_PLUGIN__MUJOCO_SYSTEM_HPP_
