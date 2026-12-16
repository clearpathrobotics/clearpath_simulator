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

#include "mujoco_plugin_common/mujoco_handle.hpp"

#include "rclcpp/rclcpp.hpp"

namespace mujoco_plugin_common
{

MujocoHandle::MujocoHandle() : logger_(rclcpp::get_logger("mujoco"))
{
}

MujocoHandle::MujocoHandle(const rclcpp::Logger& logger) : logger_(logger)
{
}

void MujocoHandle::update_model(const mjModel* model)
{
  model_ = model;
}

void MujocoHandle::update_data(mjData* data)
{
  data_ = data;
}

const mjModel* MujocoHandle::model() const
{
  return model_;
}

const mjData* MujocoHandle::data() const
{
  return data_;
}

mjData* MujocoHandle::data_mutable() const
{
  return data_;
}

double MujocoHandle::sim_time() const
{
  return data_->time;
}

bool MujocoHandle::is_valid_id(const mjtObj type, const std::size_t id) const
{
  if (id < object_count(type))
  {
    return true;
  }
  RCLCPP_ERROR(logger_, "invalid %s id %zu (model has %zu)", mju_type2Str(type), id, object_count(type));
  return false;
}

std::optional<std::size_t> MujocoHandle::name_to_id(const mjtObj type, const std::string& name) const
{
  const int id = mj_name2id(model_, type, name.c_str());
  if (id < 0)
  {
    RCLCPP_ERROR(logger_, "no %s named '%s'", mju_type2Str(type), name.c_str());
    return std::nullopt;
  }
  return static_cast<std::size_t>(id);
}

std::optional<std::string> MujocoHandle::id_to_name(const mjtObj type, const std::size_t id) const
{
  const char* name = mj_id2name(model_, type, static_cast<int>(id));
  if (name == nullptr)
  {
    RCLCPP_ERROR(logger_, "%s id %zu has no name", mju_type2Str(type), id);
    return std::nullopt;
  }
  return std::string(name);
}

std::size_t MujocoHandle::object_count(const mjtObj type) const
{
  switch (type)
  {
    case mjOBJ_BODY:
    case mjOBJ_XBODY:
      return model_->nbody;
    case mjOBJ_JOINT:
      return model_->njnt;
    case mjOBJ_DOF:
      return model_->nv;
    case mjOBJ_GEOM:
      return model_->ngeom;
    case mjOBJ_SITE:
      return model_->nsite;
    case mjOBJ_CAMERA:
      return model_->ncam;
    case mjOBJ_LIGHT:
      return model_->nlight;
    case mjOBJ_FLEX:
      return model_->nflex;
    case mjOBJ_MESH:
      return model_->nmesh;
    case mjOBJ_SKIN:
      return model_->nskin;
    case mjOBJ_HFIELD:
      return model_->nhfield;
    case mjOBJ_TEXTURE:
      return model_->ntex;
    case mjOBJ_MATERIAL:
      return model_->nmat;
    case mjOBJ_PAIR:
      return model_->npair;
    case mjOBJ_EXCLUDE:
      return model_->nexclude;
    case mjOBJ_EQUALITY:
      return model_->neq;
    case mjOBJ_TENDON:
      return model_->ntendon;
    case mjOBJ_ACTUATOR:
      return model_->nu;
    case mjOBJ_SENSOR:
      return model_->nsensor;
    case mjOBJ_NUMERIC:
      return model_->nnumeric;
    case mjOBJ_TEXT:
      return model_->ntext;
    case mjOBJ_TUPLE:
      return model_->ntuple;
    case mjOBJ_KEY:
      return model_->nkey;
    case mjOBJ_PLUGIN:
      return model_->nplugin;
    default:
      return 0;
  }
}

std::optional<geometry_msgs::msg::Point> MujocoHandle::get_body_position(const std::size_t body_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_BODY, body_id))
  {
    return std::nullopt;
  }
  const mjtNum* p = data_->xpos + 3 * body_id;
  geometry_msgs::msg::Point position;
  position.x = p[0];
  position.y = p[1];
  position.z = p[2];
  return position;
}

std::optional<geometry_msgs::msg::Quaternion> MujocoHandle::get_body_orientation(const std::size_t body_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_BODY, body_id))
  {
    return std::nullopt;
  }
  const mjtNum* q = data_->xquat + 4 * body_id;
  geometry_msgs::msg::Quaternion orientation;
  orientation.w = q[0];
  orientation.x = q[1];
  orientation.y = q[2];
  orientation.z = q[3];
  return orientation;
}

std::optional<geometry_msgs::msg::Twist> MujocoHandle::get_object_velocity(const mjtObj type, const std::size_t id,
                                                                           const bool local_frame) const
{
  if (!is_valid_id(type, id))
  {
    return std::nullopt;
  }
  mjtNum result[6];
  mj_objectVelocity(model_, data_, type, static_cast<int>(id), result, local_frame ? 1 : 0);
  geometry_msgs::msg::Twist velocity;
  velocity.angular.x = result[0];
  velocity.angular.y = result[1];
  velocity.angular.z = result[2];
  velocity.linear.x = result[3];
  velocity.linear.y = result[4];
  velocity.linear.z = result[5];
  return velocity;
}

std::optional<std::size_t> MujocoHandle::find_joint_actuator(const std::size_t joint_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_JOINT, joint_id))
  {
    return std::nullopt;
  }
  for (std::size_t actuator = 0; actuator < object_count(mjtObj::mjOBJ_ACTUATOR); ++actuator)
  {
    // actuator_trnid has two transmission targets per actuator; [0] is the driven joint's id.
    if (model_->actuator_trntype[actuator] == mjtTrn::mjTRN_JOINT &&
        static_cast<std::size_t>(model_->actuator_trnid[2 * actuator]) == joint_id)
    {
      return actuator;
    }
  }
  return std::nullopt;
}

std::optional<double> MujocoHandle::get_joint_position(const std::size_t joint_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_JOINT, joint_id))
  {
    return std::nullopt;
  }
  // jnt_qposadr maps a joint id to its slot in the packed qpos array.
  return data_->qpos[model_->jnt_qposadr[joint_id]];
}

std::optional<double> MujocoHandle::get_joint_velocity(const std::size_t joint_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_JOINT, joint_id))
  {
    return std::nullopt;
  }
  return data_->qvel[model_->jnt_dofadr[joint_id]];
}

std::optional<double> MujocoHandle::get_joint_effort(const std::size_t joint_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_JOINT, joint_id))
  {
    return std::nullopt;
  }
  return data_->qfrc_actuator[model_->jnt_dofadr[joint_id]];
}

bool MujocoHandle::set_joint_position(const std::size_t joint_id, const double value)
{
  if (!is_valid_id(mjtObj::mjOBJ_JOINT, joint_id))
  {
    return false;
  }
  data_->qpos[model_->jnt_qposadr[joint_id]] = value;
  return true;
}

bool MujocoHandle::set_joint_velocity(const std::size_t joint_id, const double value)
{
  if (!is_valid_id(mjtObj::mjOBJ_JOINT, joint_id))
  {
    return false;
  }
  data_->qvel[model_->jnt_dofadr[joint_id]] = value;
  return true;
}

std::optional<double> MujocoHandle::get_sensor_value(const std::size_t sensor_id, const std::size_t axis) const
{
  if (!is_valid_id(mjtObj::mjOBJ_SENSOR, sensor_id))
  {
    return std::nullopt;
  }
  const std::size_t dim = static_cast<std::size_t>(model_->sensor_dim[sensor_id]);
  if (axis >= dim)
  {
    RCLCPP_ERROR(logger_, "sensor %zu has no axis %zu (dim %zu)", sensor_id, axis, dim);
    return std::nullopt;
  }
  return data_->sensordata[model_->sensor_adr[sensor_id] + axis];
}

bool MujocoHandle::set_actuator_command(const std::size_t actuator_id, const double value)
{
  if (!is_valid_id(mjtObj::mjOBJ_ACTUATOR, actuator_id))
  {
    return false;
  }
  data_->ctrl[actuator_id] = value;
  return true;
}

std::optional<mjtSensor> MujocoHandle::get_sensor_type(const std::size_t sensor_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_SENSOR, sensor_id))
  {
    return std::nullopt;
  }
  return static_cast<mjtSensor>(model_->sensor_type[sensor_id]);
}

std::optional<std::size_t> MujocoHandle::get_sensor_objid(const std::size_t sensor_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_SENSOR, sensor_id))
  {
    return std::nullopt;
  }
  return static_cast<std::size_t>(model_->sensor_objid[sensor_id]);
}

std::optional<CameraResolution> MujocoHandle::get_camera_resolution(const std::size_t camera_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_CAMERA, camera_id))
  {
    return std::nullopt;
  }
  return CameraResolution{ model_->cam_resolution[2 * camera_id], model_->cam_resolution[2 * camera_id + 1] };
}

std::optional<double> MujocoHandle::get_camera_fovy(const std::size_t camera_id) const
{
  if (!is_valid_id(mjtObj::mjOBJ_CAMERA, camera_id))
  {
    return std::nullopt;
  }
  return model_->cam_fovy[camera_id];
}

}  // namespace mujoco_plugin_common
