#ifndef PYRIDESCENCE_PY_SCREEN_EFFECT_HPP
#define PYRIDESCENCE_PY_SCREEN_EFFECT_HPP

#include <memory>
#include <stdexcept>
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>

#include <glk/texture.hpp>
#include <glk/frame_buffer.hpp>
#include <glk/texture_renderer.hpp>
#include <glk/texture_renderer_input.hpp>
#include <glk/effects/screen_effect.hpp>

#include "py_drawable.hpp"

namespace py = pybind11;

// Trampoline class to allow implementing glk::ScreenEffect in Python.
// As with PyDrawable, every class in the glk::ScreenEffect hierarchy must be bound with py::smart_holder
// so that trampoline_self_life_support keeps the Python part alive while C++ holds a std::shared_ptr to it.
class PyScreenEffect : public glk::ScreenEffect, public py::trampoline_self_life_support {
public:
  void set_size(const Eigen::Vector2i& size) override {
    py::gil_scoped_acquire acquire;
    py::function override = py::get_override(static_cast<const glk::ScreenEffect*>(this), "set_size");
    if (override) {
      override(size);
      return;
    }
    glk::ScreenEffect::set_size(size);
  }

  void draw(
    const glk::TextureRenderer& renderer,
    const glk::Texture& color_texture,
    const glk::Texture& depth_texture,
    const glk::TextureRendererInput::Ptr& input,
    glk::FrameBuffer* frame_buffer) override {
    // draw() is called in the rendering thread while the GIL is released (e.g., in spin_once()).
    // PYBIND11_OVERRIDE is not used because it would pass the textures to Python as copies (Texture is not copyable),
    // and the objects owned by the viewer must be passed as references.
    py::gil_scoped_acquire acquire;
    py::function override = py::get_override(static_cast<const glk::ScreenEffect*>(this), "draw");
    if (!override) {
      throw std::runtime_error("glk.ScreenEffect.draw() is not implemented");
    }

    constexpr auto ref = py::return_value_policy::reference;
    override(py::cast(renderer, ref), py::cast(color_texture, ref), py::cast(depth_texture, ref), input, py::cast(frame_buffer, ref));
  }
};

/// @brief Make a screen effect safe to be released in any thread.
///        The viewer may release the screen effect in the rendering thread without the GIL
///        (e.g., when another effect is selected in the viewer menu). Releasing a Python-derived effect requires the GIL.
///        Other effects are returned as is.
inline std::shared_ptr<glk::ScreenEffect> make_gil_safe_screen_effect(const std::shared_ptr<glk::ScreenEffect>& effect) {
  if (!dynamic_cast<const PyScreenEffect*>(effect.get())) {
    return effect;
  }

  auto holder = new std::shared_ptr<glk::ScreenEffect>(effect);
  return std::shared_ptr<glk::ScreenEffect>(effect.get(), [holder](glk::ScreenEffect*) {
    if (python_alive()) {
      py::gil_scoped_acquire acquire;
      delete holder;
    } else {
      // Leak the effect because the Python part cannot be released after the interpreter is finalized
    }
  });
}

#endif
