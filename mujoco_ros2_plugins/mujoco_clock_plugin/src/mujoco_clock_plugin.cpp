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

#include "mujoco_clock_plugin/mujoco_clock_plugin.hpp"

#include <memory>

#include <mujoco/mjplugin.h>

#include "mujoco_plugin_common/plugin_registrar.hpp"

namespace mujoco_clock_plugin
{
mujoco_plugin_common::BaseMujocoPluginUniquePtr ClockPublisher::createPlugin()
{
  return std::make_unique<ClockPublisher>();
}

bool ClockPublisher::configure()
{
  // rate <= 0 publishes every simulation step.
  get_config("rate", rate_, ParamOptional);
  set_publish_rate(rate_);

  init_node("mujoco_clock");
  publisher_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
  return true;
}

void ClockPublisher::compute()
{
  if (!is_ready_to_publish())
  {
    return;
  }

  rosgraph_msgs::msg::Clock msg;
  msg.clock = stamp();
  publisher_->publish(msg);
}

mjPLUGIN_LIB_INIT(mujoco_clock)
{
  mujoco_plugin_common::registerPlugin<ClockPublisher>({ "rate" });
}

}  // namespace mujoco_clock_plugin
