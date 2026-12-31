#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include <gtest/gtest.h>

#include "fira_perception/depth_to_cloud.hpp"

using fira_perception::CameraIntrinsics;
using fira_perception::DepthSliceParams;
using fira_perception::RigidTransform;
using fira_perception::extract_lidar_slice;

namespace
{

std::vector<std::uint8_t> make_depth_u16_bytes(const std::vector<std::uint16_t> & values)
{
  std::vector<std::uint8_t> bytes(values.size() * 2);
  for (std::size_t i = 0; i < values.size(); ++i) {
    bytes[2 * i] = static_cast<std::uint8_t>(values[i] & 0xFF);
    bytes[2 * i + 1] = static_cast<std::uint8_t>((values[i] >> 8) & 0xFF);
  }
  return bytes;
}

std::vector<std::uint8_t> make_depth_f32_bytes(const std::vector<float> & values)
{
  std::vector<std::uint8_t> bytes(values.size() * sizeof(float));
  std::memcpy(bytes.data(), values.data(), bytes.size());
  return bytes;
}

RigidTransform optical_to_ros()
{
  return RigidTransform::from_translation_quaternion(0.0, 0.0, 0.0, -0.5, 0.5, -0.5, 0.5);
}

}  // namespace

TEST(DepthToCloudTest, OpticalRotationMapsAxesCorrectly)
{
  const auto tf = optical_to_ros();
  const auto p = tf.apply(0.2, 0.3, 1.5);
  EXPECT_NEAR(p.x, 1.5, 1e-6);
  EXPECT_NEAR(p.y, -0.2, 1e-6);
  EXPECT_NEAR(p.z, -0.3, 1e-6);
}

TEST(DepthToCloudTest, FiltersByHeightBandAndFlattensZ)
{
  // 1x3 image: top pixel (v=0) is above, middle (v=1) is on horizon, bottom (v=2) is below.
  const CameraIntrinsics cam{10.0, 10.0, 0.0, 1.0, 1, 3};
  const auto bytes = make_depth_u16_bytes({1000, 1000, 1000});  // all 1.0 m

  DepthSliceParams params;
  params.min_depth = 0.2;
  params.max_depth = 4.0;
  params.height_offset = 0.0;
  params.height_tolerance = 0.05;
  params.angle_bin_deg = 0.0;
  params.pixel_stride = 1;

  const auto pts = extract_lidar_slice(
    bytes.data(), bytes.size(), 1, 3, 2, "16UC1", false, cam, optical_to_ros(), params);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 1.0, 1e-6);
  EXPECT_NEAR(pts[0].y, 0.0, 1e-6);
  EXPECT_NEAR(pts[0].z, 0.0, 1e-6);
}

TEST(DepthToCloudTest, KeepsNearestHitPerAzimuthBin)
{
  // Two pixels at the same horizontal angle (center column), one closer than the other.
  // With camera at z = 0.02 m and tolerance 0.05 m, both rows hit inside the slice.
  const CameraIntrinsics cam{100.0, 100.0, 0.0, 0.5, 1, 2};
  const auto bytes = make_depth_u16_bytes({1200, 800});  // 1.2 m and 0.8 m

  DepthSliceParams params;
  params.min_depth = 0.2;
  params.max_depth = 4.0;
  params.height_offset = 0.0;
  params.height_tolerance = 0.05;
  params.angle_bin_deg = 1.0;
  params.pixel_stride = 1;

  const auto pts = extract_lidar_slice(
    bytes.data(), bytes.size(), 1, 2, 2, "16UC1", false, cam, optical_to_ros(), params);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 0.8, 1e-6);
  EXPECT_NEAR(pts[0].y, 0.0, 1e-6);
  EXPECT_NEAR(pts[0].z, 0.0, 1e-6);
}

TEST(DepthToCloudTest, SupportsFloat32AndRejectsOutOfRange)
{
  const CameraIntrinsics cam{100.0, 100.0, 1.5, 0.0, 4, 1};
  const auto bytes = make_depth_f32_bytes({0.0F, 0.1F, 1.5F, 5.0F});

  DepthSliceParams params;
  params.min_depth = 0.2;
  params.max_depth = 4.0;
  params.height_offset = 0.0;
  params.height_tolerance = 0.05;
  params.angle_bin_deg = 0.0;
  params.pixel_stride = 1;

  const auto pts = extract_lidar_slice(
    bytes.data(), bytes.size(), 4, 1, 16, "32FC1", false, cam, optical_to_ros(), params);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 1.5, 1e-6);
  EXPECT_NEAR(pts[0].y, -0.0075, 1e-6);
}

TEST(DepthToCloudTest, RespectsHeightOffsetAndPixelStride)
{
  const CameraIntrinsics cam{100.0, 100.0, 1.0, 0.0, 3, 1};
  const auto bytes = make_depth_u16_bytes({1000, 1000, 1000});
  const auto tf = RigidTransform::from_translation_quaternion(
    0.0, 0.0, 0.126, -0.5, 0.5, -0.5, 0.5);

  DepthSliceParams params;
  params.height_offset = 0.126;
  params.height_tolerance = 0.01;
  params.angle_bin_deg = 0.0;
  params.pixel_stride = 2;

  const auto pts = extract_lidar_slice(
    bytes.data(), bytes.size(), 3, 1, 6, "16UC1", false, cam, tf, params);
  ASSERT_EQ(pts.size(), 2u);
  EXPECT_NEAR(pts[0].y, 0.01, 1e-6);
  EXPECT_NEAR(pts[1].y, -0.01, 1e-6);
  EXPECT_NEAR(pts[0].z, 0.126, 1e-6);
}

TEST(DepthToCloudTest, FiltersByRadialRangeNotOpticalZ)
{
  // Two pixels both with optical Z = 3.5 m (< 4.0 m max_depth):
  // - u=0: cx=100, fx=100 -> x_opt = -3.5 m -> radial = hypot(3.5, 3.5) ~= 4.95 m (rejected)
  // - u=100: cx=100 -> x_opt = 0.0 m -> radial = 3.5 m (kept)
  const CameraIntrinsics cam{100.0, 100.0, 100.0, 0.0, 101, 1};
  std::vector<std::uint16_t> depths(101, 0);
  depths[0] = 3500;
  depths[100] = 3500;
  const auto bytes = make_depth_u16_bytes(depths);

  DepthSliceParams params;
  params.min_depth = 0.15;
  params.max_depth = 4.0;
  params.height_tolerance = 0.05;
  params.angle_bin_deg = 0.0;
  params.pixel_stride = 1;

  const auto pts = extract_lidar_slice(
    bytes.data(), bytes.size(), 101, 1, 202, "16UC1", false, cam, optical_to_ros(), params);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, 3.5, 1e-6);
  EXPECT_NEAR(pts[0].y, 0.0, 1e-6);
}
