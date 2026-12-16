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

#include "mujoco_camera_plugin/mujoco_camera_plugin.hpp"

#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include <mujoco/mjplugin.h>

#include "mujoco_camera_plugin/camera_renderer.hpp"
#include "mujoco_plugin_common/plugin_registrar.hpp"
#include "sensor_msgs/image_encodings.hpp"

namespace mujoco_camera_plugin
{
mujoco_plugin_common::BaseMujocoPluginUniquePtr CameraPublisher::createPlugin()
{
  return std::make_unique<CameraPublisher>();
}

CameraPublisher::~CameraPublisher() = default;

bool CameraPublisher::configure()
{
  get_config("frame_id", frame_id_, ParamOptional);
  get_config("rate", rate_, ParamOptional);
  set_publish_rate(rate_);

  std::string camera;
  if (!get_config("camera", camera, ParamRequired))
  {
    return false;
  }
  const auto camera_id = mujoco_.name_to_id(mjtObj::mjOBJ_CAMERA, camera);
  if (!camera_id)
  {
    return false;
  }
  const std::size_t camera_index = *camera_id;

  const auto resolution = mujoco_.get_camera_resolution(camera_index);
  if (!resolution)
  {
    return false;
  }
  width_ = resolution->width;
  height_ = resolution->height;
  if (width_ <= 0 || height_ <= 0)
  {
    RCLCPP_ERROR(logger(), "camera '%s' has invalid resolution %dx%d", camera.c_str(), width_, height_);
    return false;
  }
  const auto fovy = mujoco_.get_camera_fovy(camera_index);
  if (!fovy)
  {
    return false;
  }

  std::string image_topic = camera + "/color";
  get_config("topic", image_topic, ParamOptional);
  std::string depth_topic = camera + "/depth";
  get_config("depth_topic", depth_topic, ParamOptional);
  std::string info_topic = camera + "/camera_info";
  get_config("info_topic", info_topic, ParamOptional);

  renderer_ = CameraRenderer::create(mujoco_.model(), camera_index, width_, height_);

  build_static_messages(*fovy);

  init_node("mujoco_camera_" + camera);
  image_pub_ = node_->create_publisher<sensor_msgs::msg::Image>(image_topic, rclcpp::SensorDataQoS());
  depth_pub_ = node_->create_publisher<sensor_msgs::msg::Image>(depth_topic, rclcpp::SensorDataQoS());
  info_pub_ = node_->create_publisher<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::SensorDataQoS());
  return true;
}

void CameraPublisher::compute()
{
  if (!is_ready_to_publish())
  {
    return;
  }

  renderer_->render(mujoco_.model(), mujoco_.data_mutable());

  const rclcpp::Time timestamp = stamp();
  const auto& depth = renderer_->depth();
  std::memcpy(image_.data.data(), renderer_->color().data(), renderer_->color().size());
  std::memcpy(depth_image_.data.data(), depth.data(), depth.size() * sizeof(depth[0]));
  image_.header.stamp = timestamp;
  depth_image_.header.stamp = timestamp;
  info_.header.stamp = timestamp;
  image_pub_->publish(image_);
  depth_pub_->publish(depth_image_);
  info_pub_->publish(info_);
}

void CameraPublisher::build_static_messages(const double fovy)
{
  const std::size_t pixel_count = static_cast<std::size_t>(width_) * static_cast<std::size_t>(height_);

  image_.header.frame_id = frame_id_;
  image_.width = width_;
  image_.height = height_;
  image_.step = width_ * 3;
  image_.encoding = sensor_msgs::image_encodings::RGB8;
  image_.data.resize(pixel_count * 3);

  depth_image_.header.frame_id = frame_id_;
  depth_image_.width = width_;
  depth_image_.height = height_;
  depth_image_.step = width_ * sizeof(float);
  depth_image_.encoding = sensor_msgs::image_encodings::TYPE_32FC1;
  depth_image_.data.resize(pixel_count * sizeof(float));

  const double focal = (1.0 / std::tan((fovy * M_PI / 180.0) / 2.0)) * height_ / 2.0;
  info_.header.frame_id = frame_id_;
  info_.width = width_;
  info_.height = height_;
  info_.distortion_model = "plumb_bob";
  info_.d.assign(5, 0.0);
  info_.k = { focal, 0.0, width_ / 2.0, 0.0, focal, height_ / 2.0, 0.0, 0.0, 1.0 };
  info_.r = { 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0 };
  info_.p = { focal, 0.0, width_ / 2.0, 0.0, 0.0, focal, height_ / 2.0, 0.0, 0.0, 0.0, 1.0, 0.0 };
}

mjPLUGIN_LIB_INIT(mujoco_camera)
{
  mujoco_plugin_common::registerPlugin<CameraPublisher>(
      { "camera", "topic", "depth_topic", "info_topic", "frame_id", "rate" });
}

}  // namespace mujoco_camera_plugin
