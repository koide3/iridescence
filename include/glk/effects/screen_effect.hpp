#ifndef GLK_SCREEN_EFFECT_HPP
#define GLK_SCREEN_EFFECT_HPP

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <glk/texture.hpp>
#include <glk/glsl_shader.hpp>
#include <glk/frame_buffer.hpp>
#include <glk/texture_renderer.hpp>

namespace glk {

class TextureRenderer;

/// @brief ScreenEffect is an abstract base class for screen-space post-processing effects.
///        It reads the color and depth textures of the rendered scene and writes the result to a frame buffer.
class ScreenEffect {
public:
  ScreenEffect() {}
  virtual ~ScreenEffect() {}

  /// @brief Set the size of the screen effect.
  /// @note  Called when the effect is set to a canvas and whenever the canvas size changes,
  ///        so it is always called before the first draw().
  /// @param size The new size (canvas size in pixels).
  virtual void set_size(const Eigen::Vector2i& size) {}

  /// @brief Draw the screen effect.
  /// @param renderer      Texture renderer used to draw full-screen quads.
  /// @param color_texture Color texture of the rendered scene.
  /// @param depth_texture Depth texture of the rendered scene.
  /// @param input         Additional inputs. GLCanvas sets "view_matrix" and "projection_matrix" (Eigen::Matrix4f),
  ///                      and "normal_texture" (GLuint) when the normal buffer is enabled.
  /// @param frame_buffer  Frame buffer to write the result to.
  ///                      If nullptr, the result is written to the currently bound frame buffer.
  /// @note  FrameBuffer::unbind() binds the default frame buffer (0), not the previously bound one.
  virtual void draw(
    const TextureRenderer& renderer,
    const glk::Texture& color_texture,
    const glk::Texture& depth_texture,
    const TextureRendererInput::Ptr& input,
    glk::FrameBuffer* frame_buffer = nullptr) = 0;
};

}  // namespace glk

#endif