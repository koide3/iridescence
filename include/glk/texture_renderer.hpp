#ifndef GLK_TEXTURE_RENDERER_HPP
#define GLK_TEXTURE_RENDERER_HPP

#include <array>
#include <unordered_map>

#include <GL/gl3w.h>
#include <glk/glsl_shader.hpp>
#include <glk/frame_buffer.hpp>
#include <glk/texture_renderer_input.hpp>

namespace glk {

class PlainRendering;

/**
 * @brief TextureRenderer draws a full-screen quad to the currently bound frame buffer.
 *        It can be used to render textures or non-textured quads to be colored by a shader.
 */
class TextureRenderer {
public:
  TextureRenderer();
  ~TextureRenderer();

  /// @brief Draw the given color texture to the frame buffer using the plain rendering effect.
  /// @param color_texture The color texture to be drawn to the frame buffer.
  void draw(const glk::Texture& color_texture);

  /// @brief Draw a full-screen quad using the given shader.
  /// @note  This method does not call shader.use() but uses
  ///        shader.attrib("vert_position") to get the position
  ///        attribute location.
  /// @param shader The shader to be used for rendering.
  void draw_plain(glk::GLSLShader& shader) const;

private:
  GLuint vao;
  GLuint vbo;

  std::shared_ptr<glk::PlainRendering> plain_effect;
};

}  // namespace glk

#endif