#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace fira_perception
{

struct Point3
{
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct CameraIntrinsics
{
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  std::uint32_t width = 0;
  std::uint32_t height = 0;

  bool valid() const
  {
    return fx > 0.0 && fy > 0.0 && width > 0 && height > 0;
  }

  CameraIntrinsics scaled_to(std::uint32_t target_w, std::uint32_t target_h) const
  {
    if (!valid() || target_w == 0 || target_h == 0 ||
      (target_w == width && target_h == height))
    {
      return *this;
    }
    const double sx = static_cast<double>(target_w) / static_cast<double>(width);
    const double sy = static_cast<double>(target_h) / static_cast<double>(height);
    return {fx * sx, fy * sy, cx * sx, cy * sy, target_w, target_h};
  }
};

struct RigidTransform
{
  double tx = 0.0;
  double ty = 0.0;
  double tz = 0.0;
  double r[3][3] = {
    {1.0, 0.0, 0.0},
    {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}
  };

  static RigidTransform from_translation_quaternion(
    double tx, double ty, double tz,
    double qx, double qy, double qz, double qw)
  {
    RigidTransform tf;
    tf.tx = tx;
    tf.ty = ty;
    tf.tz = tz;

    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (norm <= 0.0) {
      return tf;
    }
    const double x = qx / norm;
    const double y = qy / norm;
    const double z = qz / norm;
    const double w = qw / norm;

    tf.r[0][0] = 1.0 - 2.0 * (y * y + z * z);
    tf.r[0][1] = 2.0 * (x * y - z * w);
    tf.r[0][2] = 2.0 * (x * z + y * w);

    tf.r[1][0] = 2.0 * (x * y + z * w);
    tf.r[1][1] = 1.0 - 2.0 * (x * x + z * z);
    tf.r[1][2] = 2.0 * (y * z - x * w);

    tf.r[2][0] = 2.0 * (x * z - y * w);
    tf.r[2][1] = 2.0 * (y * z + x * w);
    tf.r[2][2] = 1.0 - 2.0 * (x * x + y * y);

    return tf;
  }

  Point3 apply(double x, double y, double z) const
  {
    return {
      tx + r[0][0] * x + r[0][1] * y + r[0][2] * z,
      ty + r[1][0] * x + r[1][1] * y + r[1][2] * z,
      tz + r[2][0] * x + r[2][1] * y + r[2][2] * z
    };
  }
};

struct DepthSliceParams
{
  double min_depth = 0.15;
  double max_depth = 4.0;
  double height_offset = 0.0;
  double height_tolerance = 0.05;
  double angle_bin_deg = 0.5;
  int pixel_stride = 2;
};

inline std::uint16_t read_u16(const std::uint8_t * ptr, bool big_endian)
{
  if (big_endian) {
    return static_cast<std::uint16_t>(
      (static_cast<std::uint16_t>(ptr[0]) << 8) | static_cast<std::uint16_t>(ptr[1]));
  }
  return static_cast<std::uint16_t>(
    static_cast<std::uint16_t>(ptr[0]) | (static_cast<std::uint16_t>(ptr[1]) << 8));
}

inline float read_f32(const std::uint8_t * ptr, bool big_endian)
{
  std::uint32_t bits = 0;
  if (big_endian) {
    bits =
      (static_cast<std::uint32_t>(ptr[0]) << 24) |
      (static_cast<std::uint32_t>(ptr[1]) << 16) |
      (static_cast<std::uint32_t>(ptr[2]) << 8) |
      static_cast<std::uint32_t>(ptr[3]);
  } else {
    bits =
      static_cast<std::uint32_t>(ptr[0]) |
      (static_cast<std::uint32_t>(ptr[1]) << 8) |
      (static_cast<std::uint32_t>(ptr[2]) << 16) |
      (static_cast<std::uint32_t>(ptr[3]) << 24);
  }
  float value = 0.0F;
  std::memcpy(&value, &bits, sizeof(value));
  return value;
}

inline bool is_supported_depth_encoding(const std::string & encoding)
{
  return encoding == "16UC1" || encoding == "mono16" || encoding == "32FC1";
}

// Back-projects a depth image into target_frame, keeps points within
// height_offset +/- height_tolerance, and optionally keeps only the nearest
// hit per azimuth bin to mimic a 2D LiDAR scan.
inline std::vector<Point3> extract_lidar_slice(
  const std::uint8_t * data,
  std::size_t data_size,
  std::uint32_t width,
  std::uint32_t height,
  std::uint32_t step,
  const std::string & encoding,
  bool is_bigendian,
  const CameraIntrinsics & raw_intrinsics,
  const RigidTransform & optical_to_target,
  const DepthSliceParams & params)
{
  if (!data || width == 0 || height == 0 || !raw_intrinsics.valid() ||
    !is_supported_depth_encoding(encoding))
  {
    return {};
  }

  const bool is_u16 = (encoding == "16UC1" || encoding == "mono16");
  const std::size_t elem_size = is_u16 ? sizeof(std::uint16_t) : sizeof(float);
  if (step < static_cast<std::size_t>(width) * elem_size ||
    data_size < static_cast<std::size_t>(height - 1) * step +
    static_cast<std::size_t>(width) * elem_size)
  {
    return {};
  }

  const CameraIntrinsics cam = raw_intrinsics.scaled_to(width, height);
  const double inv_fx = 1.0 / cam.fx;
  const double inv_fy = 1.0 / cam.fy;
  const std::uint32_t stride = static_cast<std::uint32_t>(std::max(1, params.pixel_stride));
  const double z_tol = std::max(0.0, params.height_tolerance);
  const double z_target = params.height_offset;
  const double min_r = std::max(0.0, params.min_depth);
  const double max_r = std::max(0.0, params.max_depth);
  const double min_r2 = min_r * min_r;
  const double max_r2 = max_r * max_r;

  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  const bool use_binning = params.angle_bin_deg > 0.0;
  std::size_t num_bins = 0;
  double inv_bin_rad = 0.0;
  std::vector<double> bin_best_r2;
  std::vector<Point3> bin_points;
  std::vector<bool> bin_filled;
  std::vector<Point3> unbinned;

  if (use_binning) {
    const double bin_rad = params.angle_bin_deg * (kPi / 180.0);
    num_bins = std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(kTwoPi / bin_rad)));
    inv_bin_rad = static_cast<double>(num_bins) / kTwoPi;
    bin_best_r2.assign(num_bins, std::numeric_limits<double>::infinity());
    bin_points.resize(num_bins);
    bin_filled.assign(num_bins, false);
  }

  for (std::uint32_t v = 0; v < height; v += stride) {
    const std::uint8_t * row = data + static_cast<std::size_t>(v) * step;
    const double y_norm = (static_cast<double>(v) - cam.cy) * inv_fy;

    for (std::uint32_t u = 0; u < width; u += stride) {
      const std::uint8_t * px = row + static_cast<std::size_t>(u) * elem_size;
      double depth = 0.0;
      if (is_u16) {
        const std::uint16_t raw = read_u16(px, is_bigendian);
        if (raw == 0) {
          continue;
        }
        depth = static_cast<double>(raw) * 0.001;
      } else {
        depth = static_cast<double>(read_f32(px, is_bigendian));
      }

      if (!std::isfinite(depth) || depth <= 0.0) {
        continue;
      }

      const double x_opt = (static_cast<double>(u) - cam.cx) * inv_fx * depth;
      const double y_opt = y_norm * depth;
      Point3 p = optical_to_target.apply(x_opt, y_opt, depth);

      if (std::abs(p.z - z_target) > z_tol) {
        continue;
      }
      const double r2 = p.x * p.x + p.y * p.y;
      if (r2 < min_r2 || r2 > max_r2) {
        continue;
      }
      p.z = z_target;

      if (use_binning) {
        const double angle = std::atan2(p.y, p.x);
        const double raw_idx = (angle + kPi) * inv_bin_rad;
        const std::size_t idx = std::min<std::size_t>(
          num_bins - 1,
          static_cast<std::size_t>(std::max(0.0, std::floor(raw_idx))));
        if (r2 < bin_best_r2[idx]) {
          bin_best_r2[idx] = r2;
          bin_points[idx] = p;
          bin_filled[idx] = true;
        }
      } else {
        unbinned.push_back(p);
      }
    }
  }

  if (!use_binning) {
    return unbinned;
  }

  std::vector<Point3> out;
  out.reserve(num_bins);
  for (std::size_t i = 0; i < num_bins; ++i) {
    if (bin_filled[i]) {
      out.push_back(bin_points[i]);
    }
  }
  return out;
}

}  // namespace fira_perception
