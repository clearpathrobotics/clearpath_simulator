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

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>

#include "mujoco_plugin_common/mujoco_handle.hpp"
#include "mujoco_plugin_common/plugin_common.hpp"
#include "mujoco_plugin_common/plugin_registrar.hpp"

namespace
{
constexpr char MODEL_XML[] = R"(
<mujoco>
  <option timestep="0.002"/>
  <extension>
    <plugin plugin="test.plugin_common"/>
  </extension>
  <worldbody>
    <body name="probe">
      <plugin plugin="test.plugin_common">
        <config key="text" value="hello"/>
        <config key="flag" value="TRUE"/>
        <config key="count" value="42"/>
        <config key="ratio" value="0.25"/>
      </plugin>
    </body>
    <body name="box" pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.1"/>
    </body>
    <camera name="cam" fovy="60" resolution="64 48"/>
  </worldbody>
</mujoco>
)";

/// What the test plugin saw; the registrar owns the plugin, so it reports through here.
struct Observed
{
  std::string text;
  bool flag = false;
  int count = 0;
  double ratio = 0.0;
  bool optional_missing_ok = false;
  bool required_missing_ok = true;
  std::vector<std::pair<double, int64_t>> time_and_stamp;
  int resets = 0;
};

Observed& observed()
{
  static Observed instance;
  return instance;
}

class TestPlugin : public mujoco_plugin_common::BaseMujocoPlugin
{
public:
  static constexpr const char* plugin_name = "test.plugin_common";

  static mujoco_plugin_common::BaseMujocoPluginUniquePtr createPlugin()
  {
    return std::make_unique<TestPlugin>();
  }

protected:
  bool configure() override
  {
    get_config("text", observed().text, ParamRequired);
    get_config("flag", observed().flag, ParamRequired);
    get_config("count", observed().count, ParamRequired);
    get_config("ratio", observed().ratio, ParamRequired);
    std::string absent;
    observed().optional_missing_ok = get_config("absent", absent, ParamOptional);
    observed().required_missing_ok = get_config("absent", absent, ParamRequired);
    return true;
  }

  void compute() override
  {
    observed().time_and_stamp.emplace_back(mujoco_.sim_time(), stamp().nanoseconds());
  }

  void reset() override
  {
    ++observed().resets;
  }
};

class PluginCommonTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    mujoco_plugin_common::registerPlugin<TestPlugin>({ "text", "flag", "count", "ratio", "absent" });
  }

  void SetUp() override
  {
    observed() = Observed();
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    ASSERT_EQ(mj_addBufferVFS(&vfs, "model.xml", MODEL_XML, sizeof(MODEL_XML) - 1), 0);
    char error[1000] = "";
    model_ = mj_loadXML("model.xml", &vfs, error, sizeof(error));
    mj_deleteVFS(&vfs);
    ASSERT_NE(model_, nullptr) << error;
    data_ = mj_makeData(model_);
  }

  void TearDown() override
  {
    mj_deleteData(data_);
    mj_deleteModel(model_);
  }

  void step(const int count)
  {
    for (int i = 0; i < count; ++i)
    {
      mj_step(model_, data_);
    }
  }

  mjModel* model_ = nullptr;
  mjData* data_ = nullptr;
};

TEST_F(PluginCommonTest, GetConfigParsesEachType)
{
  step(3);
  EXPECT_EQ(observed().text, "hello");
  EXPECT_TRUE(observed().flag);
  EXPECT_EQ(observed().count, 42);
  EXPECT_DOUBLE_EQ(observed().ratio, 0.25);
  EXPECT_TRUE(observed().optional_missing_ok);
  EXPECT_FALSE(observed().required_missing_ok);
}

TEST_F(PluginCommonTest, StampRoundsSimTimeToNearestNanosecond)
{
  step(100);
  ASSERT_FALSE(observed().time_and_stamp.empty());
  for (const auto& [time, stamp] : observed().time_and_stamp)
  {
    EXPECT_EQ(stamp, std::llround(time * 1e9)) << "at sim time " << time;
  }
}

TEST_F(PluginCommonTest, ResetReachesThePlugin)
{
  step(3);
  mj_resetData(model_, data_);
  EXPECT_EQ(observed().resets, 1);
}

TEST_F(PluginCommonTest, HandleLooksUpAndValidatesIds)
{
  mujoco_plugin_common::MujocoHandle handle(rclcpp::get_logger("test_plugin_common"));
  handle.update_model(model_);
  handle.update_data(data_);

  EXPECT_TRUE(handle.name_to_id(mjOBJ_BODY, "box").has_value());
  EXPECT_FALSE(handle.name_to_id(mjOBJ_BODY, "missing").has_value());
  EXPECT_EQ(handle.object_count(mjOBJ_CAMERA), 1u);
  EXPECT_FALSE(handle.is_valid_id(mjOBJ_CAMERA, 1));

  const auto resolution = handle.get_camera_resolution(0);
  ASSERT_TRUE(resolution.has_value());
  EXPECT_EQ(resolution->width, 64);
  EXPECT_EQ(resolution->height, 48);
  EXPECT_DOUBLE_EQ(handle.get_camera_fovy(0).value_or(0.0), 60.0);
  EXPECT_FALSE(handle.get_camera_fovy(1).has_value());
}

TEST(ResolvePackagePath, ResolvesPackageUrisAndRejectsMissingFiles)
{
  const auto resolved = mujoco_plugin_common::resolve_package_path("package://ament_index_cpp/package.xml");
  ASSERT_TRUE(resolved.has_value());
  EXPECT_EQ(mujoco_plugin_common::resolve_package_path(*resolved), resolved);
  EXPECT_FALSE(mujoco_plugin_common::resolve_package_path("package://ament_index_cpp/missing.xml"));
  EXPECT_FALSE(mujoco_plugin_common::resolve_package_path("package://not_a_package/package.xml"));
  EXPECT_FALSE(mujoco_plugin_common::resolve_package_path("/does/not/exist"));
}
}  // namespace
