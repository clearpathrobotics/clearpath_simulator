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

#include "mujoco_laserscan_plugin/mujoco_laserscan_plugin.hpp"

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <mujoco/mjplugin.h>
#include <mujoco/mujoco.h>

#include "mujoco_plugin_common/plugin_registrar.hpp"

namespace mujoco_laserscan_plugin
{
namespace
{
struct Beam
{
  std::string site_name;
  std::size_t sensor_id;
};
}  // namespace

mujoco_plugin_common::BaseMujocoPluginUniquePtr LaserScanPublisher::createPlugin()
{
  return std::make_unique<LaserScanPublisher>();
}

bool LaserScanPublisher::configure()
{
  std::string prefix;
  std::string topic = "/scan";

  bool valid = true;
  valid &= get_config("frame_id", frame_id_, ParamOptional);
  valid &= get_config("range_min", range_min_, ParamOptional);
  valid &= get_config("range_max", range_max_, ParamRequired);
  valid &= get_config("angle_min", angle_min_, ParamRequired);
  valid &= get_config("angle_max", angle_max_, ParamRequired);
  valid &= get_config("rate", rate_, ParamOptional);
  valid &= get_config("site", prefix, ParamRequired);
  valid &= get_config("topic", topic, ParamOptional);
  if (!valid)
  {
    return false;
  }

  set_publish_rate(rate_);

  // <replicate> expands the <rangefinder> into one sensor per ray site, already
  // cast by MuJoCo. Gather this scanner's rangefinders; zero-padded names sort
  // into increasing-angle order.
  std::vector<Beam> beams;
  for (std::size_t sensor_id = 0; sensor_id < mujoco_.object_count(mjtObj::mjOBJ_SENSOR); ++sensor_id)
  {
    const auto type = mujoco_.get_sensor_type(sensor_id);
    if (!type || *type != mjtSensor::mjSENS_RANGEFINDER)
    {
      continue;
    }
    const auto sensor_site_id = mujoco_.get_sensor_objid(sensor_id);
    if (!sensor_site_id)
    {
      continue;
    }
    const auto name = mujoco_.id_to_name(mjtObj::mjOBJ_SITE, *sensor_site_id);
    if (name && name->rfind(prefix, 0) == 0)
    {
      beams.push_back({ *name, sensor_id });
    }
  }
  std::sort(beams.begin(), beams.end(), [](const Beam& a, const Beam& b) { return a.site_name < b.site_name; });
  for (const auto& beam : beams)
  {
    beam_sensor_ids_.push_back(beam.sensor_id);
  }
  if (beam_sensor_ids_.empty())
  {
    RCLCPP_ERROR(logger(), "no rangefinder on a site starting with '%s' (%zu sensors checked)", prefix.c_str(),
                 mujoco_.object_count(mjtObj::mjOBJ_SENSOR));
    return false;
  }

  init_node("mujoco_laserscan_" + frame_id_);
  publisher_ = node_->create_publisher<sensor_msgs::msg::LaserScan>(topic, rclcpp::SensorDataQoS());
  return true;
}

void LaserScanPublisher::compute()
{
  if (!is_ready_to_publish())
  {
    return;
  }

  const std::size_t beam_count = beam_sensor_ids_.size();
  const double angle_increment = beam_count > 1 ? (angle_max_ - angle_min_) / static_cast<double>(beam_count - 1) : 0.0;

  sensor_msgs::msg::LaserScan msg;
  msg.header.stamp = stamp();
  msg.header.frame_id = frame_id_;
  msg.angle_min = angle_min_;
  msg.angle_max = angle_max_;
  msg.angle_increment = angle_increment;
  msg.scan_time = publish_period();
  msg.range_min = range_min_;
  msg.range_max = range_max_;
  msg.ranges.resize(beam_count);

  for (std::size_t beam_index = 0; beam_index < beam_count; ++beam_index)
  {
    const auto beam_range = mujoco_.get_sensor_value(beam_sensor_ids_[beam_index]);
    // REP-117: no return within range is +inf.
    const float range = (!beam_range || *beam_range < 0.0 || *beam_range > range_max_) ?
                            std::numeric_limits<float>::infinity() :
                            static_cast<float>(*beam_range);
    msg.ranges[beam_index] = range;
  }

  publisher_->publish(msg);
}

mjPLUGIN_LIB_INIT(mujoco_laserscan)
{
  mujoco_plugin_common::registerPlugin<LaserScanPublisher>(
      { "site", "topic", "frame_id", "range_min", "range_max", "angle_min", "angle_max", "rate" });
}

}  // namespace mujoco_laserscan_plugin
