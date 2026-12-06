#include <guik/camera/static_projection_control.hpp>

#include <cmath>
#include <iostream>
#include <imgui.h>

namespace guik {

StaticProjectionControl::StaticProjectionControl(const Eigen::Vector2i& image_size, const Eigen::Matrix3f& camera_matrix, const Eigen::Vector2f& depth_range)
: canvas_size(image_size),
  image_size_(image_size),
  camera_matrix_(camera_matrix),
  near_(depth_range[0]),
  far_(depth_range[1]) {}

StaticProjectionControl::~StaticProjectionControl() {}

void StaticProjectionControl::set_size(const Eigen::Vector2i& size) {
  canvas_size = size;
}

void StaticProjectionControl::set_depth_range(const Eigen::Vector2f& range) {
  near_ = range[0];
  far_ = range[1];
}

void StaticProjectionControl::set_camera_matrix(const Eigen::Vector2i& image_size, const Eigen::Matrix3f& camera_matrix) {
  image_size_ = image_size;
  camera_matrix_ = camera_matrix;
}

Eigen::Matrix4f StaticProjectionControl::projection_matrix() const {
  // The view matrix (e.g., StaticCameraControl) gives eye coordinates in the OpenGL convention (X = right, Y = up, looking at -Z),
  // that is, OpenCV camera coordinates with Y and Z flipped: (x_cv, y_cv, z_cv) = (x_e, -y_e, -z_e).
  // A point is projected to the pixel (u, v) = (fx * x_cv / z_cv + s * y_cv / z_cv + cx, fy * y_cv / z_cv + cy).
  // Pixel centers are at integer coordinates in OpenCV, so the image spans [-0.5, W - 0.5] x [-0.5, H - 0.5],
  // which is mapped to NDC [-1, 1] x [1, -1] (the image Y axis points down).
  const float w = static_cast<float>(image_size_[0]);
  const float h = static_cast<float>(image_size_[1]);
  const float fx = camera_matrix_(0, 0);
  const float fy = camera_matrix_(1, 1);
  const float s = camera_matrix_(0, 1);
  const float cx = camera_matrix_(0, 2) + 0.5f;
  const float cy = camera_matrix_(1, 2) + 0.5f;

  Eigen::Matrix4f proj = Eigen::Matrix4f::Zero();
  proj(0, 0) = 2.0f * fx / w;
  proj(0, 1) = -2.0f * s / w;
  proj(0, 2) = 1.0f - 2.0f * cx / w;
  proj(1, 1) = 2.0f * fy / h;
  proj(1, 2) = 2.0f * cy / h - 1.0f;
  proj(2, 2) = -(far_ + near_) / (far_ - near_);
  proj(2, 3) = -2.0f * far_ * near_ / (far_ - near_);
  proj(3, 2) = -1.0f;

  return proj;
}

void StaticProjectionControl::draw_ui() {
  ImGui::Text("Image size: %d x %d", image_size_[0], image_size_[1]);
  ImGui::Text("fx, fy: %.2f, %.2f", camera_matrix_(0, 0), camera_matrix_(1, 1));
  ImGui::Text("cx, cy: %.2f, %.2f", camera_matrix_(0, 2), camera_matrix_(1, 2));
  ImGui::Text("Near, far: %.3g, %.3g", near_, far_);
  if (canvas_size.minCoeff() > 0 && image_size_.minCoeff() > 0) {
    const float image_aspect = image_size_[0] / static_cast<float>(image_size_[1]);
    const float canvas_aspect = canvas_size[0] / static_cast<float>(canvas_size[1]);
    if (std::abs(image_aspect - canvas_aspect) > 1e-2f) {
      ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.0f, 1.0f), "Aspect ratio differs from the canvas (stretched)");
    }
  }
}

std::string StaticProjectionControl::name() const {
  return "STATIC";
}

void StaticProjectionControl::load(std::istream& ist) {
  std::string token, name;
  ist >> token >> name;

  ist >> token >> image_size_[0] >> image_size_[1];
  ist >> token;
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      ist >> camera_matrix_(i, j);
    }
  }
  ist >> token >> near_;
  ist >> token >> far_;
}

void StaticProjectionControl::save(std::ostream& ost) const {
  ost << "image_size: " << image_size_[0] << " " << image_size_[1] << std::endl;
  ost << "camera_matrix: " << std::endl << camera_matrix_ << std::endl;
  ost << "near: " << near_ << std::endl;
  ost << "far: " << far_ << std::endl;
}

}  // namespace guik
