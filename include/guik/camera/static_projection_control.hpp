#ifndef GUIK_STATIC_PROJECTION_CONTROL_HPP
#define GUIK_STATIC_PROJECTION_CONTROL_HPP

#include <guik/camera/projection_control.hpp>

namespace guik {

/// @brief Perspective projection defined by a pinhole camera intrinsic matrix (OpenCV convention).
///        The camera image (image_size) is mapped to the whole canvas regardless of the canvas size,
///        so that rendered objects stay aligned with a camera image drawn as the background (set_bg_texture()).
///        Combined with StaticCameraControl, this enables AR-like visualization.
class StaticProjectionControl : public ProjectionControl {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  /// @brief Constructor.
  /// @param image_size     Size of the camera image (width, height) that camera_matrix is defined for.
  /// @param camera_matrix  Camera intrinsic matrix [[fx, s, cx], [0, fy, cy], [0, 0, 1]] (OpenCV convention:
  ///                       pixel centers are at integer coordinates and the origin is the center of the top-left pixel).
  /// @param depth_range    Near and far clipping distances.
  StaticProjectionControl(const Eigen::Vector2i& image_size, const Eigen::Matrix3f& camera_matrix, const Eigen::Vector2f& depth_range = Eigen::Vector2f(1e-3f, 1e3f));
  ~StaticProjectionControl();

  /// @brief Set the canvas size. The projection does not depend on it (the camera image is mapped to the whole canvas).
  virtual void set_size(const Eigen::Vector2i& size) override;

  /// @brief Set the near and far clipping distances.
  /// @note  The viewer sets the depth range of the camera control (CameraControl::depth_range()) while the mouse is on the canvas.
  virtual void set_depth_range(const Eigen::Vector2f& range) override;

  /// @brief Set the camera intrinsic matrix and the image size it is defined for.
  void set_camera_matrix(const Eigen::Vector2i& image_size, const Eigen::Matrix3f& camera_matrix);

  /// @brief Image size that the camera matrix is defined for.
  const Eigen::Vector2i& image_size() const { return image_size_; }
  /// @brief Camera intrinsic matrix.
  const Eigen::Matrix3f& camera_matrix() const { return camera_matrix_; }
  /// @brief Near and far clipping distances.
  Eigen::Vector2f depth_range() const { return Eigen::Vector2f(near_, far_); }

  virtual Eigen::Matrix4f projection_matrix() const override;

  virtual void draw_ui() override;

  // io
  virtual std::string name() const override;
  virtual void load(std::istream& ist) override;
  virtual void save(std::ostream& ost) const override;

private:
  Eigen::Vector2i canvas_size;     // Canvas size (only for display)
  Eigen::Vector2i image_size_;     // Image size that camera_matrix_ is defined for
  Eigen::Matrix3f camera_matrix_;  // Camera intrinsic matrix

  float near_;  // Near clipping plane distance (near, far are reserved in MSVC!!)
  float far_;   // Far clipping plane distance
};

}  // namespace guik

#endif
