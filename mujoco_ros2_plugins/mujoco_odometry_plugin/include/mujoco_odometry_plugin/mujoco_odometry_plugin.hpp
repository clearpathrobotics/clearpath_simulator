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

#ifndef MUJOCO_ODOMETRY_PLUGIN__MUJOCO_ODOMETRY_PLUGIN_HPP_
#define MUJOCO_ODOMETRY_PLUGIN__MUJOCO_ODOMETRY_PLUGIN_HPP_

#include <cstddef>
#include <memory>
#include <string>

#include <mujoco/mujoco.h>

#include "mujoco_plugin_common/plugin_common.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace mujoco_odometry_plugin
{
/// @brief Mirrors one body's pose/twist onto an odometry topic, optionally broadcasting TF.
class OdometryPublisher : public mujoco_plugin_common::RosMujocoPlugin
{
public:
  static constexpr const char* plugin_name = "mujoco.odometry";

  static mujoco_plugin_common::BaseMujocoPluginUniquePtr createPlugin();

protected:
  void compute() override;
  bool configure() override;

private:
  std::size_t body_id_ = 0;
  std::string frame_id_ = "odom";
  std::string child_frame_id_ = "base_link";
  bool broadcast_tf_ = true;
  double rate_ = 0.0;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace mujoco_odometry_plugin

#endif  // MUJOCO_ODOMETRY_PLUGIN__MUJOCO_ODOMETRY_PLUGIN_HPP_
