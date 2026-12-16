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

#ifndef MUJOCO_LASERSCAN_PLUGIN__MUJOCO_LASERSCAN_PLUGIN_HPP_
#define MUJOCO_LASERSCAN_PLUGIN__MUJOCO_LASERSCAN_PLUGIN_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include "mujoco_plugin_common/plugin_common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace mujoco_laserscan_plugin
{
/// @brief Publishes a LaserScan built from a scanner's replicated rangefinder sensors.
class LaserScanPublisher : public mujoco_plugin_common::RosMujocoPlugin
{
public:
  static constexpr const char* plugin_name = "mujoco.laserscan";

  static mujoco_plugin_common::BaseMujocoPluginUniquePtr createPlugin();

protected:
  void compute() override;
  bool configure() override;

private:
  std::string frame_id_ = "laser";
  double range_min_ = 0.05;
  double range_max_ = 30.0;
  double angle_min_ = -2.35619;
  double angle_max_ = 2.35619;
  double rate_ = 10.0;
  std::vector<std::size_t> beam_sensor_ids_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
};

}  // namespace mujoco_laserscan_plugin

#endif  // MUJOCO_LASERSCAN_PLUGIN__MUJOCO_LASERSCAN_PLUGIN_HPP_
