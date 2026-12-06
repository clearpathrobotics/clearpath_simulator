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

#ifndef MUJOCO_CAMERA_PLUGIN__MUJOCO_CAMERA_PLUGIN_HPP_
#define MUJOCO_CAMERA_PLUGIN__MUJOCO_CAMERA_PLUGIN_HPP_

#include <memory>
#include <string>

#include "mujoco_plugin_common/plugin_common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace mujoco_camera_plugin
{
class CameraRenderer;

/// @brief Renders a fixed MuJoCo camera off-screen and publishes color, depth, and camera info.
class CameraPublisher : public mujoco_plugin_common::RosMujocoPlugin
{
public:
  static constexpr const char* plugin_name = "mujoco.camera";

  static mujoco_plugin_common::BaseMujocoPluginUniquePtr createPlugin();

  ~CameraPublisher() override;

protected:
  void compute() override;
  bool configure() override;

private:
  void build_static_messages(const double fovy);

  std::string frame_id_ = "camera";
  double rate_ = 15.0;
  int width_ = 0;
  int height_ = 0;

  std::unique_ptr<CameraRenderer> renderer_;

  sensor_msgs::msg::Image image_;
  sensor_msgs::msg::Image depth_image_;
  sensor_msgs::msg::CameraInfo info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
};

}  // namespace mujoco_camera_plugin

#endif  // MUJOCO_CAMERA_PLUGIN__MUJOCO_CAMERA_PLUGIN_HPP_
