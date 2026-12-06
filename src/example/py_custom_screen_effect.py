#!/usr/bin/python3
# Screen-space post-processing effect implemented in Python (edge detection on the depth buffer)
import numpy
from pyridescence import *

# Vertex shader for a full-screen quad drawn by glk.TextureRenderer.draw_plain().
# The quad vertices are given as "vert_position" in NDC coordinates ([-1, 1]).
VERTEX_SHADER = """
#version 330
in vec3 vert_position;
out vec2 texcoord;

void main() {
  texcoord = 0.5 * vert_position.xy + vec2(0.5, 0.5);
  gl_Position = vec4(vert_position, 1.0);
}
"""

# Fragment shader: darkens pixels where the linearized depth changes sharply (silhouette edges)
FRAGMENT_SHADER = """
#version 330
uniform sampler2D color_sampler;
uniform sampler2D depth_sampler;
uniform mat4 inv_projection_matrix;
uniform vec2 inv_screen_size;
uniform float edge_strength;

in vec2 texcoord;
out vec4 color;

float view_depth(vec2 uv) {
  float d = texture(depth_sampler, uv).x;
  vec4 p = inv_projection_matrix * vec4(0.0, 0.0, d * 2.0 - 1.0, 1.0);
  return -p.z / p.w;
}

void main() {
  float c = view_depth(texcoord);
  float dx = view_depth(texcoord + vec2(inv_screen_size.x, 0.0)) - view_depth(texcoord - vec2(inv_screen_size.x, 0.0));
  float dy = view_depth(texcoord + vec2(0.0, inv_screen_size.y)) - view_depth(texcoord - vec2(0.0, inv_screen_size.y));
  float edge = clamp(edge_strength * length(vec2(dx, dy)) / max(c, 1e-3), 0.0, 1.0);

  vec4 base = texture(color_sampler, texcoord);
  color = vec4(base.rgb * (1.0 - edge), base.a);
}
"""


class EdgeEffect(glk.ScreenEffect):
  def __init__(self):
    super().__init__()  # Mandatory for Python-derived screen effects

    # GL objects (including shaders) must be created on the GUI thread after the viewer is created
    self.shader = glk.GLSLShader()
    if not self.shader.attach_source_code(VERTEX_SHADER, gl.VERTEX_SHADER) or \
       not self.shader.attach_source_code(FRAGMENT_SHADER, gl.FRAGMENT_SHADER) or \
       not self.shader.link_program():
      raise RuntimeError('failed to build the edge effect shader')

    self.size = numpy.array([1920, 1080])
    self.edge_strength = 20.0

  # Called when the effect is set to the viewer and whenever the canvas size changes
  def set_size(self, size):
    self.size = numpy.array(size)

  # Called every frame in the rendering thread.
  # color_texture / depth_texture: rendered scene, input: view/projection matrices,
  # frame_buffer: destination (None means the currently bound frame buffer).
  # Do not keep the arguments other than input after draw() returns: they are owned by the viewer.
  def draw(self, renderer, color_texture, depth_texture, input, frame_buffer):
    projection_matrix = input.get_matrix('projection_matrix')
    if projection_matrix is None:
      return

    if frame_buffer is not None:
      frame_buffer.bind()

    self.shader.use()
    self.shader.set_uniform('color_sampler', 0)
    self.shader.set_uniform('depth_sampler', 1)
    self.shader.set_uniform('inv_projection_matrix', numpy.linalg.inv(projection_matrix).astype(numpy.float32))
    self.shader.set_uniform('inv_screen_size', (1.0 / self.size).astype(numpy.float32))
    self.shader.set_uniform('edge_strength', self.edge_strength)

    color_texture.bind(gl.TEXTURE0)
    depth_texture.bind(gl.TEXTURE0 + 1)
    renderer.draw_plain(self.shader)  # draw_plain() does not call shader.use()
    depth_texture.unbind(gl.TEXTURE0 + 1)
    color_texture.unbind(gl.TEXTURE0)

    self.shader.unuse()

    if frame_buffer is not None:
      frame_buffer.unbind()


def main():
  viewer = guik.viewer()
  viewer.disable_xy_grid()
  viewer.use_orbit_camera_control(15.0)

  # Random boxes to show the edges
  rng = numpy.random.default_rng(0)
  for i in range(32):
    pos = rng.uniform([-5.0, -5.0, 0.0], [5.0, 5.0, 2.0])
    viewer.update_cube(f'cube_{i}', guik.Rainbow().translate(pos).scale(rng.uniform(0.3, 1.0)))

  effect = EdgeEffect()
  viewer.set_screen_effect(effect)

  effects = {
    'edge (python)': effect,
    'plain': glk.PlainRendering(),
    'ssao': glk.ScreenSpaceAmbientOcclusion(),
    'normal': glk.ScreenSpaceAttributeEstimation(rendering_type=glk.ScreenSpaceAttributeEstimation.NORMAL),
  }
  names = list(effects.keys())
  current = 0

  def callback():
    nonlocal current
    imgui.begin('effect', True, imgui.WindowFlags_AlwaysAutoResize)
    changed, current = imgui.combo('effect', current, names)
    if changed:
      viewer.set_screen_effect(effects[names[current]])
    _, effect.edge_strength = imgui.drag_float('edge strength', effect.edge_strength, 0.1, 0.0, 100.0)
    imgui.end()

  viewer.register_ui_callback('effect_ui', callback)
  viewer.spin()

if __name__ == '__main__':
  main()
