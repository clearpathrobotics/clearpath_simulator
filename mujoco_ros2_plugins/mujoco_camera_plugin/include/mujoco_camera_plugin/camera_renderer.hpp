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

#ifndef MUJOCO_CAMERA_PLUGIN__CAMERA_RENDERER_HPP_
#define MUJOCO_CAMERA_PLUGIN__CAMERA_RENDERER_HPP_

#include <cstddef>
#include <memory>
#include <vector>

#include <EGL/egl.h>
#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

namespace mujoco_camera_plugin
{
/// @brief Owns the OpenGL context and MuJoCo render state for one fixed camera.
///
/// Every C rendering call (mjv_*, mjr_*, EGL/GLFW) and every int/size_t cast lives
/// behind this boundary, so callers work only with ROS-ready C++ buffers.
class CameraRenderer
{
public:
  /// @brief Builds a renderer for the given fixed camera. Throws std::runtime_error on failure.
  static std::unique_ptr<CameraRenderer> create(const mjModel* model, const std::size_t camera_index, const int width,
                                                const int height);

  virtual ~CameraRenderer();

  CameraRenderer(const CameraRenderer&) = delete;
  CameraRenderer& operator=(const CameraRenderer&) = delete;

  /// @brief Renders the current simulation state into color() and depth().
  void render(const mjModel* model, mjData* data);

  /// @brief RGB8 pixels, top-row-first, size width * height * 3.
  const std::vector<unsigned char>& color() const
  {
    return color_;
  }
  /// @brief Metric depth in meters, top-row-first, size width * height.
  const std::vector<float>& depth() const
  {
    return depth_;
  }

private:
  CameraRenderer() = default;

  bool setup(const mjModel* model, const std::size_t camera_index, const int width, const int height);
  bool init_gl();
  bool init_egl();
  void cleanup_egl();
  void make_current();

  int width_ = 0;
  int height_ = 0;
  float near_ = 0.0f;
  float depth_scale_ = 1.0f;

  mjvOption option_;
  mjvScene scene_;
  mjrContext context_;
  mjvCamera camera_;
  mjrRect viewport_;

  std::vector<unsigned char> rgb_buffer_;  // as read from GL, bottom-row-first
  std::vector<float> raw_depth_;           // as read from GL, non-linear in [0, 1]
  std::vector<unsigned char> color_;       // corrected, top-row-first RGB8
  std::vector<float> depth_;               // corrected, metric, top-row-first

  bool gl_ready_ = false;
  bool use_egl_ = false;
  GLFWwindow* window_ = nullptr;
  EGLDisplay egl_display_ = EGL_NO_DISPLAY;
  EGLContext egl_context_ = EGL_NO_CONTEXT;
  EGLSurface egl_surface_ = EGL_NO_SURFACE;
};

}  // namespace mujoco_camera_plugin

#endif  // MUJOCO_CAMERA_PLUGIN__CAMERA_RENDERER_HPP_
