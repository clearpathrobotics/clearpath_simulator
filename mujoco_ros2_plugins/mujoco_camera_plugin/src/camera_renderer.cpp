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

#include "mujoco_camera_plugin/camera_renderer.hpp"

#include <cstring>
#include <stdexcept>

#include <EGL/eglext.h>
#include <rclcpp/logging.hpp>

namespace mujoco_camera_plugin
{
std::unique_ptr<CameraRenderer> CameraRenderer::create(const mjModel* model, const std::size_t camera_index,
                                                       const int width, const int height)
{
  std::unique_ptr<CameraRenderer> renderer(new CameraRenderer());
  if (!renderer->setup(model, camera_index, width, height))
  {
    throw std::runtime_error("failed to create an OpenGL context for the camera (GLFW and EGL both unavailable)");
  }
  return renderer;
}

CameraRenderer::~CameraRenderer()
{
  if (!gl_ready_)
  {
    return;
  }
  make_current();
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  if (use_egl_)
  {
    cleanup_egl();
  }
  else if (window_ != nullptr)
  {
    glfwDestroyWindow(window_);
  }
}

bool CameraRenderer::setup(const mjModel* model, const std::size_t camera_index, const int width, const int height)
{
  width_ = width;
  height_ = height;

  // Zero the render structs up front so ~CameraRenderer can always free them safely.
  mjv_defaultOption(&option_);
  mjv_defaultScene(&scene_);
  mjr_defaultContext(&context_);
  mjv_defaultCamera(&camera_);

  // Try GLFW (a hidden window) first, then fall back to EGL for headless hosts.
  if (!init_gl())
  {
    return false;
  }
  gl_ready_ = true;

  // Keep rays and sites out of the rendered image.
  option_.flags[mjtVisFlag::mjVIS_RANGEFINDER] = 0;
  for (std::size_t i = 0; i < mjNGROUP; ++i)
  {
    option_.sitegroup[i] = 0;
  }

  // Allocate scene geoms for the model plus slack for MuJoCo's decorative geoms.
  const int max_geom = model->ngeom + 1000;
  mjv_makeScene(model, &scene_, max_geom);
  // Build the GPU render context and point it at an off-screen framebuffer.
  mjr_makeContext(model, &context_, mjtFontScale::mjFONTSCALE_100);
  mjr_setBuffer(mjtFramebuffer::mjFB_OFFSCREEN, &context_);
  mjr_resizeOffscreen(width, height, &context_);

  // Lock rendering to the requested fixed camera.
  camera_.type = mjtCamera::mjCAMERA_FIXED;
  camera_.fixedcamid = static_cast<int>(camera_index);
  viewport_ = { 0, 0, width, height };

  // Constants to linearize OpenGL's non-linear depth buffer (values in [0, 1]).
  near_ = static_cast<float>(model->vis.map.znear * model->stat.extent);
  const float far = static_cast<float>(model->vis.map.zfar * model->stat.extent);
  depth_scale_ = 1.0f - near_ / far;

  const std::size_t pixel_count = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
  rgb_buffer_.resize(pixel_count * 3);
  raw_depth_.resize(pixel_count);
  color_.resize(pixel_count * 3);
  depth_.resize(pixel_count);
  return true;
}

void CameraRenderer::render(const mjModel* model, mjData* data)
{
  make_current();
  // Snapshot the simulation state into the scene, draw it, then read the pixels back.
  mjv_updateScene(model, data, &option_, nullptr, &camera_, mjtCatBit::mjCAT_ALL, &scene_);
  mjr_render(viewport_, &scene_, &context_);
  mjr_readPixels(rgb_buffer_.data(), raw_depth_.data(), viewport_, &context_);

  const std::size_t width = static_cast<std::size_t>(width_);
  const std::size_t height = static_cast<std::size_t>(height_);

  // MuJoCo/OpenGL fills the buffers bottom-row-first while ROS images are top-row-first,
  // so each source row is copied into the vertically mirrored destination row.
  const std::size_t color_row_bytes = width * 3;
  for (std::size_t src_row = 0; src_row < height; ++src_row)
  {
    const std::size_t dst_row = height - 1 - src_row;
    std::memcpy(&color_[dst_row * color_row_bytes], &rgb_buffer_[src_row * color_row_bytes], color_row_bytes);
  }

  for (std::size_t src_row = 0; src_row < height; ++src_row)
  {
    const std::size_t dst_row = height - 1 - src_row;
    const float* src = &raw_depth_[src_row * width];
    float* dst = &depth_[dst_row * width];
    for (std::size_t col = 0; col < width; ++col)
    {
      // Convert the non-linear depth sample in [0, 1] to metric depth in meters.
      dst[col] = near_ / (1.0f - src[col] * depth_scale_);
    }
  }
}

// Creates an off-screen OpenGL context: GLFW hidden window first, EGL as fallback.
bool CameraRenderer::init_gl()
{
  if (glfwInit())
  {
    glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
    window_ = glfwCreateWindow(1, 1, "mujoco_camera", nullptr, nullptr);
    if (window_ != nullptr)
    {
      glfwMakeContextCurrent(window_);
      use_egl_ = false;
      return true;
    }
  }
  RCLCPP_WARN(rclcpp::get_logger("mujoco.camera.renderer"), "GLFW unavailable, falling back to EGL");
  return init_egl();
}

bool CameraRenderer::init_egl()
{
  egl_display_ = eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA, EGL_DEFAULT_DISPLAY, nullptr);
  EGLint major = 0, minor = 0;
  if (!eglInitialize(egl_display_, &major, &minor))
  {
    RCLCPP_ERROR(rclcpp::get_logger("mujoco.camera.renderer"), "EGL initialize failed (0x%x)", eglGetError());
    return false;
  }
  const EGLint config_attribs[] = { EGL_SURFACE_TYPE,
                                    EGL_PBUFFER_BIT,
                                    EGL_RED_SIZE,
                                    8,
                                    EGL_GREEN_SIZE,
                                    8,
                                    EGL_BLUE_SIZE,
                                    8,
                                    EGL_ALPHA_SIZE,
                                    8,
                                    EGL_DEPTH_SIZE,
                                    24,
                                    EGL_RENDERABLE_TYPE,
                                    EGL_OPENGL_BIT,
                                    EGL_NONE };
  EGLConfig config;
  EGLint num_configs = 0;
  if (!eglChooseConfig(egl_display_, config_attribs, &config, 1, &num_configs) || num_configs == 0 ||
      !eglBindAPI(EGL_OPENGL_API))
  {
    RCLCPP_ERROR(rclcpp::get_logger("mujoco.camera.renderer"), "EGL config/bind failed (0x%x)", eglGetError());
    cleanup_egl();
    return false;
  }
  egl_context_ = eglCreateContext(egl_display_, config, EGL_NO_CONTEXT, nullptr);
  const EGLint pbuffer_attribs[] = { EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE };
  egl_surface_ = eglCreatePbufferSurface(egl_display_, config, pbuffer_attribs);
  if (egl_context_ == EGL_NO_CONTEXT || egl_surface_ == EGL_NO_SURFACE ||
      !eglMakeCurrent(egl_display_, egl_surface_, egl_surface_, egl_context_))
  {
    RCLCPP_ERROR(rclcpp::get_logger("mujoco.camera.renderer"), "EGL context/surface failed (0x%x)", eglGetError());
    cleanup_egl();
    return false;
  }
  use_egl_ = true;
  return true;
}

void CameraRenderer::cleanup_egl()
{
  if (egl_display_ == EGL_NO_DISPLAY)
  {
    return;
  }
  eglMakeCurrent(egl_display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
  if (egl_surface_ != EGL_NO_SURFACE)
  {
    eglDestroySurface(egl_display_, egl_surface_);
  }
  if (egl_context_ != EGL_NO_CONTEXT)
  {
    eglDestroyContext(egl_display_, egl_context_);
  }
  eglTerminate(egl_display_);
  egl_display_ = EGL_NO_DISPLAY;
}

void CameraRenderer::make_current()
{
  if (use_egl_)
  {
    eglMakeCurrent(egl_display_, egl_surface_, egl_surface_, egl_context_);
  }
  else
  {
    glfwMakeContextCurrent(window_);
  }
}

}  // namespace mujoco_camera_plugin
