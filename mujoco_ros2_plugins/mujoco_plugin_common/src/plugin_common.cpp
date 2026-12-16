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

#include "mujoco_plugin_common/plugin_common.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <sstream>
#include <stdexcept>

#include "ament_index_cpp/get_package_prefix.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"

namespace mujoco_plugin_common
{

std::optional<std::string> resolve_package_path(const std::string& uri)
{
  const std::string scheme = "package://";
  std::string path;
  if (uri.rfind(scheme, 0) != 0)
  {
    path = uri;
  }
  else
  {
    const std::string rest = uri.substr(scheme.size());
    const auto slash = rest.find('/');
    const std::string package = rest.substr(0, slash);
    const std::string relative = (slash == std::string::npos) ? "" : rest.substr(slash + 1);
    try
    {
      path = ament_index_cpp::get_package_share_directory(package) + "/" + relative;
    }
    catch (const ament_index_cpp::PackageNotFoundError&)
    {
      return std::nullopt;
    }
  }
  if (!std::filesystem::exists(path))
  {
    return std::nullopt;
  }
  return path;
}

bool BaseMujocoPlugin::mujoco_initialize(const mjModel* model, mjData* data, const int instance, const char* name)
{
  instance_ = instance;
  name_ = name;
  mujoco_ = MujocoHandle(logger());
  mujoco_.update_model(model);
  mujoco_.update_data(data);
  return configure();
}

void BaseMujocoPlugin::mujoco_compute(const mjModel* model, mjData* data)
{
  mujoco_.update_model(model);
  mujoco_.update_data(data);
  compute();
}

rclcpp::Logger BaseMujocoPlugin::logger() const
{
  return rclcpp::get_logger(name_);
}

rclcpp::Time BaseMujocoPlugin::stamp() const
{
  // Round, not truncate: 0.01 s is 9999999.999 ns in floating point.
  return rclcpp::Time(static_cast<int64_t>(std::llround(mujoco_.sim_time() * 1e9)), RCL_ROS_TIME);
}

void RosMujocoPlugin::init_node(const std::string& name, const rclcpp::NodeOptions& options)
{
  if (!rclcpp::ok())
  {
    rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }
  std::string node_name = name;
  std::replace_if(
      node_name.begin(), node_name.end(),
      [](char c) { return !std::isalnum(static_cast<unsigned char>(c)) && c != '_'; }, '_');

  std::string node_namespace;
  get_config(std::string(namespace_config_key), node_namespace, ParamOptional);

  rclcpp::NodeOptions node_options = options;
  const std::vector<std::string> remaps = remap_arguments();
  if (!remaps.empty())
  {
    std::vector<std::string> arguments = node_options.arguments();
    arguments.push_back("--ros-args");
    arguments.insert(arguments.end(), remaps.begin(), remaps.end());
    node_options.arguments(arguments);
  }
  node_ = rclcpp::Node::make_shared(node_name, node_namespace, node_options);
}

std::vector<std::string> RosMujocoPlugin::remap_arguments() const
{
  std::string rules;
  get_config(std::string(remappings_config_key), rules, ParamOptional);

  std::vector<std::string> arguments;
  std::istringstream rule_stream(rules);
  for (std::string rule; rule_stream >> rule;)
  {
    if (rule.find(":=") == std::string::npos)
    {
      throw std::invalid_argument("remapping '" + rule + "' is not of the form from:=to");
    }
    arguments.insert(arguments.end(), { "-r", rule });
  }
  return arguments;
}

void RosMujocoPlugin::set_publish_rate(const double hz)
{
  publish_period_ = (hz > 0.0) ? 1.0 / hz : 0.0;  // hz <= 0 publishes every simulation step
}

bool RosMujocoPlugin::is_ready_to_publish()
{
  const double now = mujoco_.sim_time();
  if (now - last_period_time_ < publish_period_)
  {
    return false;
  }
  // Step by one period so publishing doesn't drift over time.
  last_period_time_ += publish_period_;
  return true;
}

rclcpp::Logger RosMujocoPlugin::logger() const
{
  return node_ ? node_->get_logger() : BaseMujocoPlugin::logger();
}

void RosMujocoPlugin::reset()
{
  last_period_time_ = 0.0;
}

}  // namespace mujoco_plugin_common
