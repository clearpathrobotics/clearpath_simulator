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

#include "mujoco_odometry_plugin/mujoco_odometry_plugin.hpp"

#include <cstddef>
#include <memory>
#include <string>

#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mujoco_plugin_common/plugin_common.hpp"
#include "mujoco_plugin_common/plugin_registrar.hpp"

namespace mujoco_odometry_plugin
{

mujoco_plugin_common::BaseMujocoPluginUniquePtr OdometryPublisher::createPlugin()
{
  return std::make_unique<OdometryPublisher>();
}

bool OdometryPublisher::configure()
{
  std::string body_name;
  std::string topic = "/odom";

  bool valid = true;
  valid &= get_config("body", body_name, ParamRequired);
  valid &= get_config("frame_id", frame_id_, ParamOptional);
  valid &= get_config("child_frame_id", child_frame_id_, ParamOptional);
  valid &= get_config("topic", topic, ParamOptional);
  valid &= get_config("rate", rate_, ParamOptional);
  valid &= get_config("broadcast_tf", broadcast_tf_, ParamOptional);

  const auto body_id = mujoco_.name_to_id(mjtObj::mjOBJ_BODY, body_name);
  valid &= body_id.has_value();
  if (!valid)
  {
    return false;
  }
  body_id_ = *body_id;

  set_publish_rate(rate_);

  init_node("mujoco_odometry");
  publisher_ = node_->create_publisher<nav_msgs::msg::Odometry>(topic, rclcpp::SensorDataQoS());
  if (broadcast_tf_)
  {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
  }
  return true;
}

void OdometryPublisher::compute()
{
  const rclcpp::Time timestamp = stamp();
  const auto position = mujoco_.get_body_position(body_id_);
  const auto orientation = mujoco_.get_body_orientation(body_id_);
  if (!position || !orientation)
  {
    return;
  }

  // Broadcast TF every step so the transform is never behind a sensor stamp
  if (tf_broadcaster_)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = timestamp;
    tf.header.frame_id = frame_id_;
    tf.child_frame_id = child_frame_id_;
    tf.transform.translation.x = position->x;
    tf.transform.translation.y = position->y;
    tf.transform.translation.z = position->z;
    tf.transform.rotation = *orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  if (!is_ready_to_publish())
  {
    return;
  }

  // Body-frame velocity as [angular, linear].
  const auto velocity = mujoco_.get_object_velocity(mjtObj::mjOBJ_XBODY, body_id_);
  if (!velocity)
  {
    return;
  }

  nav_msgs::msg::Odometry msg;
  msg.header.stamp = timestamp;
  msg.header.frame_id = frame_id_;
  msg.child_frame_id = child_frame_id_;

  msg.pose.pose.position = *position;
  msg.pose.pose.orientation = *orientation;

  msg.twist.twist = *velocity;

  publisher_->publish(msg);
}

mjPLUGIN_LIB_INIT(mujoco_odometry)
{
  mujoco_plugin_common::registerPlugin<OdometryPublisher>(
      { "body", "topic", "frame_id", "child_frame_id", "rate", "broadcast_tf" });
}

}  // namespace mujoco_odometry_plugin
