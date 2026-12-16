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

#include "mujoco_ros2_control_plugin/mujoco_system.hpp"

#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>

#include <hardware_interface/lexical_casts.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mujoco_plugin_common/mujoco_handle.hpp"

namespace mujoco_ros2_control_plugin
{
namespace
{
// Maps a ros2_control sensor state interface to the MuJoCo sensor that backs
// it: the MJCF <param> that names the sensor and the axis offset within that
// sensor's sensordata block. MuJoCo stores quaternions in w,x,y,z order.
struct MujocoSensor
{
  std::string param_name;
  std::size_t axis;
};

const std::unordered_map<std::string, MujocoSensor> mujoco_sensor_by_interface = {
  { "orientation.w", { "mujoco_orientation_sensor", 0 } },
  { "orientation.x", { "mujoco_orientation_sensor", 1 } },
  { "orientation.y", { "mujoco_orientation_sensor", 2 } },
  { "orientation.z", { "mujoco_orientation_sensor", 3 } },
  { "angular_velocity.x", { "mujoco_angular_velocity_sensor", 0 } },
  { "angular_velocity.y", { "mujoco_angular_velocity_sensor", 1 } },
  { "angular_velocity.z", { "mujoco_angular_velocity_sensor", 2 } },
  { "linear_acceleration.x", { "mujoco_linear_acceleration_sensor", 0 } },
  { "linear_acceleration.y", { "mujoco_linear_acceleration_sensor", 1 } },
  { "linear_acceleration.z", { "mujoco_linear_acceleration_sensor", 2 } },
  { "force.x", { "mujoco_force_sensor", 0 } },
  { "force.y", { "mujoco_force_sensor", 1 } },
  { "force.z", { "mujoco_force_sensor", 2 } },
  { "torque.x", { "mujoco_torque_sensor", 0 } },
  { "torque.y", { "mujoco_torque_sensor", 1 } },
  { "torque.z", { "mujoco_torque_sensor", 2 } },
};
}  // namespace

bool MujocoSystem::init_sim(const mjModel* model, mjData* data, const hardware_interface::HardwareInfo& hardware_info,
                            const rclcpp::Logger& logger)
{
  logger_ = logger;

  if (model == nullptr || data == nullptr)
  {
    RCLCPP_FATAL(logger_, "MujocoSystem '%s' was not given a MuJoCo simulation by the engine plugin.",
                 hardware_info.name.c_str());
    return false;
  }
  mujoco_ = mujoco_plugin_common::MujocoHandle(logger_);
  mujoco_.update_model(model);
  mujoco_.update_data(data);

  // Configure both independently so every joint and sensor problem is reported in one pass.
  const bool joints_ok = configure_joints(hardware_info);
  const bool sensors_ok = configure_sensors(hardware_info);
  if (!joints_ok || !sensors_ok)
  {
    return false;
  }

  // Safe: the engine plugin blocks the simulation until the hardware is loaded.
  for (const auto& joint : joints_)
  {
    if (joint.initial_position)
    {
      mujoco_.set_joint_position(joint.id, *joint.initial_position);
      mujoco_.set_joint_velocity(joint.id, joint.initial_velocity.value_or(0.0));
      // Hold the pose until the controller_manager's first write().
      if (joint.actuator && joint.command_interface == "position")
      {
        mujoco_.set_actuator_command(*joint.actuator, *joint.initial_position);
      }
    }
    else if (joint.initial_velocity)
    {
      mujoco_.set_joint_velocity(joint.id, *joint.initial_velocity);
    }
  }

  RCLCPP_INFO(logger_, "MujocoSystem '%s' ready: %zu joints, %zu sensor interfaces.", hardware_info.name.c_str(),
              joints_.size(), sensor_readings_.size());
  return true;
}

bool MujocoSystem::configure_joints(const hardware_interface::HardwareInfo& hardware_info)
{
  bool success = true;
  for (const auto& info : hardware_info.joints)
  {
    const std::optional<std::size_t> id = mujoco_.name_to_id(mjtObj::mjOBJ_JOINT, info.name);
    if (!id)
    {
      success = false;
      continue;
    }

    Joint joint;
    joint.name = info.name;
    joint.id = *id;
    joint.actuator = mujoco_.find_joint_actuator(*id);
    joint.position_state_key = info.name + "/position";
    joint.velocity_state_key = info.name + "/velocity";
    joint.effort_state_key = info.name + "/effort";

    for (const auto& state : info.state_interfaces)
    {
      std::optional<double> initial_value;
      if (!state.initial_value.empty())
      {
        try
        {
          initial_value = hardware_interface::stod(state.initial_value);
        }
        catch (const std::invalid_argument&)
        {
          RCLCPP_ERROR(logger_, "Joint '%s': initial_value '%s' of state interface '%s' is not a number.",
                       info.name.c_str(), state.initial_value.c_str(), state.name.c_str());
          success = false;
        }
      }

      if (state.name == "position")
      {
        joint.has_position_state = true;
        joint.initial_position = initial_value;
      }
      else if (state.name == "velocity")
      {
        joint.has_velocity_state = true;
        joint.initial_velocity = initial_value;
      }
      else if (state.name == "effort")
      {
        joint.has_effort_state = true;
      }
    }

    if (!info.command_interfaces.empty())
    {
      joint.command_interface = info.command_interfaces.front().name;
      joint.command_key = info.name + "/" + *joint.command_interface;

      // A commandable joint needs a MuJoCo actuator to drive it.
      if (!joint.actuator)
      {
        RCLCPP_ERROR(logger_, "Joint '%s' has command interface '%s' but no MuJoCo actuator drives it.",
                     info.name.c_str(), joint.command_interface->c_str());
        success = false;
      }
    }

    joints_.push_back(joint);
  }
  return success;
}

bool MujocoSystem::configure_sensors(const hardware_interface::HardwareInfo& hardware_info)
{
  bool success = true;
  for (const auto& sensor : hardware_info.sensors)
  {
    for (const auto& interface : sensor.state_interfaces)
    {
      const auto mapping = mujoco_sensor_by_interface.find(interface.name);
      if (mapping == mujoco_sensor_by_interface.end())
      {
        RCLCPP_ERROR(logger_, "Sensor '%s': unsupported state interface '%s'.", sensor.name.c_str(),
                     interface.name.c_str());
        success = false;
        continue;
      }
      const MujocoSensor& mujoco_sensor = mapping->second;

      const auto sensor_name_param = sensor.parameters.find(mujoco_sensor.param_name);
      if (sensor_name_param == sensor.parameters.end())
      {
        RCLCPP_ERROR(logger_, "Sensor '%s': interface '%s' requires parameter '%s'.", sensor.name.c_str(),
                     interface.name.c_str(), mujoco_sensor.param_name.c_str());
        success = false;
        continue;
      }

      const std::optional<std::size_t> sensor_id = mujoco_.name_to_id(mjtObj::mjOBJ_SENSOR, sensor_name_param->second);
      if (!sensor_id)
      {
        success = false;
        continue;
      }
      sensor_readings_.push_back({ sensor.name + "/" + interface.name, *sensor_id, mujoco_sensor.axis });
    }
  }
  return success;
}

hardware_interface::CallbackReturn MujocoSystem::on_activate(const rclcpp_lifecycle::State& /*previous_state*/)
{
  // Seed each command so an actuator holds its current pose until a controller writes to it.
  for (const auto& joint : joints_)
  {
    if (!joint.command_interface || !joint.actuator)
    {
      continue;
    }
    const double initial_command =
        (*joint.command_interface == "position") ? mujoco_.get_joint_position(joint.id).value_or(0.0) : 0.0;
    set_command(joint.command_key, initial_command);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type MujocoSystem::read(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
{
  for (const auto& joint : joints_)
  {
    if (joint.has_position_state)
    {
      if (const auto value = mujoco_.get_joint_position(joint.id))
      {
        set_state(joint.position_state_key, *value);
      }
    }
    if (joint.has_velocity_state)
    {
      if (const auto value = mujoco_.get_joint_velocity(joint.id))
      {
        set_state(joint.velocity_state_key, *value);
      }
    }
    if (joint.has_effort_state)
    {
      if (const auto value = mujoco_.get_joint_effort(joint.id))
      {
        set_state(joint.effort_state_key, *value);
      }
    }
  }
  for (const auto& reading : sensor_readings_)
  {
    if (const auto value = mujoco_.get_sensor_value(reading.sensor_id, reading.axis))
    {
      set_state(reading.interface, *value);
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type MujocoSystem::write(const rclcpp::Time& /*time*/, const rclcpp::Duration& /*period*/)
{
  for (const auto& joint : joints_)
  {
    if (!joint.command_interface || !joint.actuator)
    {
      continue;
    }
    // ros2_control writes NaN to a command interface with no new command this cycle; skip it.
    const double command = get_command<double>(joint.command_key);
    if (!std::isnan(command))
    {
      mujoco_.set_actuator_command(*joint.actuator, command);
    }
  }
  return hardware_interface::return_type::OK;
}

}  // namespace mujoco_ros2_control_plugin

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugin::MujocoSystem, hardware_interface::SystemInterface)
