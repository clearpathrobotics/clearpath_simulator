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

#ifndef MUJOCO_PLUGIN_COMMON__PLUGIN_COMMON_HPP_
#define MUJOCO_PLUGIN_COMMON__PLUGIN_COMMON_HPP_

#include <algorithm>
#include <array>
#include <cctype>
#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include <mujoco/mujoco.h>

#include "mujoco_plugin_common/mujoco_handle.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mujoco_plugin_common
{
namespace detail
{
void plugin_compute(const mjModel* model, mjData* data, int instance, int /*capability*/);
void plugin_reset(const mjModel* model, mjtNum* plugin_state, void* plugin_data, int instance);
}

/// @brief Reads the plugin's <config key="..."> value.
template <typename T>
bool get_config(const mjModel* m, const int instance, const char* key, T& value, const bool required = true)
{
  // mj_getPluginConfig returns NULL for an unknown key
  const char* raw = mj_getPluginConfig(m, instance, key);
  const std::string config_value = (raw != nullptr) ? raw : "";

  // If the config value is empty, return false if required
  if (config_value.empty())
  {
    return !required;
  }

  if constexpr (std::is_same_v<T, std::string>)
  {
    value = config_value;
  }
  else if constexpr (std::is_same_v<T, bool>)
  {
    std::string lower = config_value;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
    if (lower == "true")
    {
      value = true;
    }
    else if (lower == "false")
    {
      value = false;
    }
    else
    {
      value = std::stod(lower) != 0.0;
    }
  }
  else if constexpr (std::is_integral_v<T>)
  {
    value = static_cast<T>(std::stoll(config_value));
  }
  else
  {
    value = static_cast<T>(std::stod(config_value));
  }
  return true;
}

/// @brief Resolve a package://<pkg>/<rel> URI to an absolute path (others pass through).
/// @return The resolved path, or nullopt if the package or file does not exist.
std::optional<std::string> resolve_package_path(const std::string& uri);

class BaseMujocoPlugin
{
public:
  virtual ~BaseMujocoPlugin() = default;

  /// @brief Whether get_config() treats a missing value as an error.
  enum ParamRequirement
  {
    ParamRequired,
    ParamOptional
  };

protected:
  /// @brief Per-step plugin logic. The current model and data are available via the accessors below.
  virtual void compute() = 0;

  /// @brief One-time setup, called once by the plugin registrar before the first compute().
  /// @return False if the configuration is invalid.
  virtual bool configure() = 0;

  /// @brief Called when MuJoCo resets mjData (e.g. the viewer's reset), so sim time restarts at 0.
  virtual void reset()
  {
  }

  virtual rclcpp::Logger logger() const;

  /// @brief ROS timestamp of the current simulation step.
  rclcpp::Time stamp() const;

  template <typename T>
  bool get_config(const std::string& key, T& value, const ParamRequirement requirement) const
  {
    const bool required = requirement == ParamRequired;
    const bool valid =
        mujoco_plugin_common::get_config(mujoco_.model(), instance_.value(), key.c_str(), value, required);
    if (!valid)
    {
      RCLCPP_ERROR(logger(), "missing required config '%s'", key.c_str());
    }
    return valid;
  }

  /// @brief Wraps the current step's MuJoCo model and data; subclasses interact through this.
  MujocoHandle mujoco_;

private:
  /// @brief Called by the registrar each step; saves the current model and data, then runs compute().
  void mujoco_compute(const mjModel* model, mjData* data);

  /// @brief Called once by the plugin registrar on the first simulation step.
  bool mujoco_initialize(const mjModel* model, mjData* data, const int instance, const char* name);
  friend void ::mujoco_plugin_common::detail::plugin_compute(const mjModel* model, mjData* data, const int instance,
                                                             const int /*capability*/);
  friend void ::mujoco_plugin_common::detail::plugin_reset(const mjModel* model, mjtNum* plugin_state,
                                                           void* plugin_data, int instance);

  /// @brief The plugin instance id, assigned during initialization.
  std::optional<int> instance_;
  const char* name_ = "mujoco_plugin";
};

using BaseMujocoPluginUniquePtr = std::unique_ptr<BaseMujocoPlugin>;

/// @brief Adds a ROS 2 node to a plugin. Publish-only plugins need no executor/spin.
class RosMujocoPlugin : public BaseMujocoPlugin
{
public:
  /// @brief Namespace of the plugin's node, e.g. "r100_0000".
  static constexpr std::string_view namespace_config_key = "namespace";
  /// @brief Whitespace-separated from:=to remapping rules for the plugin's node.
  static constexpr std::string_view remappings_config_key = "remappings";
  /// @brief The <config> keys every ROS plugin accepts on top of its own.
  static constexpr std::array<std::string_view, 2> ros_config_keys = { namespace_config_key,
                                                                       remappings_config_key };

protected:
  /// @brief Creates node_ in the configured namespace with the configured remappings,
  /// initializing rclcpp if needed and sanitizing the node name.
  void init_node(const std::string& name, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  /// @brief The configured remappings as "-r from:=to" ROS arguments.
  /// @throws std::invalid_argument if a rule is not of the form from:=to.
  std::vector<std::string> remap_arguments() const;

  /// @brief Sets the publish rate in Hz. A rate <= 0 publishes every simulation step.
  void set_publish_rate(const double hz);

  /// @brief Seconds between publishes (0 when publishing every simulation step).
  double publish_period() const
  {
    return publish_period_;
  }

  /// @brief True at most once per configured period; advances the internal clock when it returns true.
  bool is_ready_to_publish();

  rclcpp::Logger logger() const override;

  void reset() override;

  rclcpp::Node::SharedPtr node_;

private:
  double publish_period_ = 0.0;
  double last_period_time_ = 0.0;
};

}  // namespace mujoco_plugin_common

#endif  // MUJOCO_PLUGIN_COMMON__PLUGIN_COMMON_HPP_
