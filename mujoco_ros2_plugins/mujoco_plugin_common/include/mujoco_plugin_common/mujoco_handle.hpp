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

#ifndef MUJOCO_PLUGIN_COMMON__MUJOCO_HANDLE_HPP_
#define MUJOCO_PLUGIN_COMMON__MUJOCO_HANDLE_HPP_

#include <cstddef>
#include <optional>
#include <string>

#include <mujoco/mujoco.h>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/logger.hpp"

namespace mujoco_plugin_common
{

/// @brief Pixel dimensions of a MuJoCo camera.
struct CameraResolution
{
  int width{ 0 };
  int height{ 0 };
};

/// @brief Wraps a MuJoCo model and its live data, exposing typed helpers so callers work
/// with object ids and ROS messages instead of raw C arrays. The engine hands a fresh
/// model/data pair each step, so this holds only borrowed pointers and is re-seated via
/// update_model()/update_data(). Every lookup validates its id, logs on failure through the
/// logger given at construction, and returns an optional the caller must handle.
class MujocoHandle
{
public:
  MujocoHandle();
  explicit MujocoHandle(const rclcpp::Logger& logger);

  /// @brief Point the handle at the current step's model and data.
  void update_model(const mjModel* model);
  void update_data(mjData* data);

  const mjModel* model() const;
  const mjData* data() const;
  mjData* data_mutable() const;

  /// @brief Current simulation time in seconds.
  double sim_time() const;

  /// @brief Look up a MuJoCo object id by name.
  std::optional<std::size_t> name_to_id(const mjtObj type, const std::string& name) const;

  /// @brief Look up a MuJoCo object's name by its id.
  std::optional<std::string> id_to_name(const mjtObj type, const std::size_t id) const;

  /// @brief Number of objects of the given type in the model.
  std::size_t object_count(const mjtObj type) const;

  /// @brief Whether id is a valid index for the given object type; logs and returns false otherwise.
  bool is_valid_id(const mjtObj type, const std::size_t id) const;

  /// @brief World-frame position of a body.
  std::optional<geometry_msgs::msg::Point> get_body_position(const std::size_t body_id) const;

  /// @brief World-frame orientation quaternion of a body.
  std::optional<geometry_msgs::msg::Quaternion> get_body_orientation(const std::size_t body_id) const;

  /// @brief Spatial velocity of an object (angular and linear).
  std::optional<geometry_msgs::msg::Twist> get_object_velocity(const mjtObj type, const std::size_t id,
                                                               const bool local_frame = true) const;

  /// @brief The actuator driving a joint, or nullopt if no actuator does.
  std::optional<std::size_t> find_joint_actuator(const std::size_t joint_id) const;

  std::optional<double> get_joint_position(const std::size_t joint_id) const;
  std::optional<double> get_joint_velocity(const std::size_t joint_id) const;
  std::optional<double> get_joint_effort(const std::size_t joint_id) const;

  /// @brief Overwrite a joint's position/velocity. Returns false if the id is invalid.
  bool set_joint_position(const std::size_t joint_id, const double value);
  bool set_joint_velocity(const std::size_t joint_id, const double value);

  /// @brief Value of one axis of a sensor's reading in mjData::sensordata.
  std::optional<double> get_sensor_value(const std::size_t sensor_id, const std::size_t axis = 0) const;

  /// @brief Write a control value to an actuator. Returns false if the id is invalid.
  bool set_actuator_command(const std::size_t actuator_id, const double value);

  std::optional<mjtSensor> get_sensor_type(const std::size_t sensor_id) const;
  std::optional<std::size_t> get_sensor_objid(const std::size_t sensor_id) const;
  std::optional<CameraResolution> get_camera_resolution(const std::size_t camera_id) const;
  std::optional<double> get_camera_fovy(const std::size_t camera_id) const;

private:
  const mjModel* model_ = nullptr;
  mjData* data_ = nullptr;
  rclcpp::Logger logger_;
};

}  // namespace mujoco_plugin_common

#endif  // MUJOCO_PLUGIN_COMMON__MUJOCO_HANDLE_HPP_
