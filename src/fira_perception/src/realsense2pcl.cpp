#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>

#include "fira_perception/depth_to_cloud.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;
using sensor_msgs::msg::PointCloud2;

namespace
{
constexpr const char * kDepthTopic = "/camera/rs2_cam_main/aligned_depth_to_color/image_raw";
constexpr const char * kCameraInfoTopic = "/camera/rs2_cam_main/color/camera_info";
constexpr const char * kOutputTopic = "/realsense/points";
constexpr const char * kTargetFrame = "laser_frame";
constexpr double kHeightOffset = 0.0;
constexpr double kHeightTolerance = 0.05;
constexpr std::int64_t kTfTimeJumpBackNs = 1'000'000'000LL;
}  // namespace

class RealSense2Pcl : public rclcpp::Node
{
public:
  RealSense2Pcl()
  : Node("realsense2pcl"),
    tf_buffer_(get_clock())
  {
    declare_double(
      "min_depth", 0.15, 0.0, 10.0,
      "Minimum radial range (m) in laser_frame, matching LiDAR range_min");
    declare_double(
      "max_depth", 4.0, 0.1, 20.0,
      "Maximum radial range (m) in laser_frame, matching LiDAR range metric");
    declare_double(
      "angle_bin_deg", 0.5, 0.0, 5.0,
      "Azimuth bin width (deg) keeping nearest hit per ray to mimic LiDAR; 0 disables binning");
    declare_int(
      "pixel_stride", 2, 1, 16,
      "Sample every Nth pixel along width and height");

    // Subscribe to /tf as best_effort: reliable /tf stalls while camera images are streaming.
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100).best_effort(),
      [this](const tf2_msgs::msg::TFMessage & msg) {on_tf(msg);});
    tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](const tf2_msgs::msg::TFMessage & msg) {on_tf_static(msg);});

    pub_ = create_publisher<PointCloud2>(kOutputTopic, 10);
    info_sub_ = create_subscription<CameraInfo>(
      kCameraInfoTopic, rclcpp::SensorDataQoS(),
      [this](const CameraInfo & info) {on_camera_info(info);});
    depth_sub_ = create_subscription<Image>(
      kDepthTopic, rclcpp::SensorDataQoS(),
      [this](const Image & img) {on_depth(img);});
  }

private:
  static rcl_interfaces::msg::ParameterDescriptor descriptor_with(const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    return descriptor;
  }

  void declare_double(
    const std::string & name, double value, double min, double max,
    const std::string & description)
  {
    auto descriptor = descriptor_with(description);
    descriptor.floating_point_range.resize(1);
    descriptor.floating_point_range[0].from_value = min;
    descriptor.floating_point_range[0].to_value = max;
    declare_parameter(name, value, descriptor);
  }

  void declare_int(
    const std::string & name, int value, int min, int max,
    const std::string & description)
  {
    auto descriptor = descriptor_with(description);
    descriptor.integer_range.resize(1);
    descriptor.integer_range[0].from_value = min;
    descriptor.integer_range[0].to_value = max;
    descriptor.integer_range[0].step = 1;
    declare_parameter(name, value, descriptor);
  }

  static std::int64_t stamp_to_ns(const builtin_interfaces::msg::Time & stamp)
  {
    return static_cast<std::int64_t>(stamp.sec) * 1'000'000'000LL +
           static_cast<std::int64_t>(stamp.nanosec);
  }

  void on_tf(const tf2_msgs::msg::TFMessage & msg)
  {
    for (const auto & tf : msg.transforms) {
      const std::int64_t ns = stamp_to_ns(tf.header.stamp);
      if (ns > 0) {
        if (has_tf_time_ && ns + kTfTimeJumpBackNs < last_tf_ns_) {
          RCLCPP_INFO(
            get_logger(),
            "Detected TF time jump backwards (simulation restart); clearing TF buffer");
          tf_buffer_.clear();
          for (const auto & [child, stf] : static_tfs_) {
            (void)child;
            tf_buffer_.setTransform(stf, "tf_listener", true);
          }
          last_tf_ns_ = ns;
        } else if (!has_tf_time_ || ns > last_tf_ns_) {
          last_tf_ns_ = ns;
          has_tf_time_ = true;
        }
      }
      tf_buffer_.setTransform(tf, "tf_listener", false);
    }
  }

  void on_tf_static(const tf2_msgs::msg::TFMessage & msg)
  {
    for (const auto & tf : msg.transforms) {
      static_tfs_[tf.child_frame_id] = tf;
      tf_buffer_.setTransform(tf, "tf_listener", true);
    }
  }

  void on_camera_info(const CameraInfo & info)
  {
    intrinsics_.fx = info.k[0];
    intrinsics_.fy = info.k[4];
    intrinsics_.cx = info.k[2];
    intrinsics_.cy = info.k[5];
    intrinsics_.width = info.width;
    intrinsics_.height = info.height;
    has_camera_info_ = intrinsics_.valid();
  }

  void on_depth(const Image & img)
  {
    if (!has_camera_info_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "Waiting for CameraInfo before converting depth");
      return;
    }

    if (!fira_perception::is_supported_depth_encoding(img.encoding)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Unsupported depth image encoding '%s' (expected 16UC1, mono16, or 32FC1)",
        img.encoding.c_str());
      return;
    }

    geometry_msgs::msg::TransformStamped tf_msg;
    try {
      const tf2::TimePoint stamp(
        std::chrono::seconds(img.header.stamp.sec) +
        std::chrono::nanoseconds(img.header.stamp.nanosec));
      try {
        tf_msg = tf_buffer_.lookupTransform(kTargetFrame, img.header.frame_id, stamp);
      } catch (const tf2::TransformException &) {
        tf_msg = tf_buffer_.lookupTransform(kTargetFrame, img.header.frame_id, tf2::TimePointZero);
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "No TF from '%s' to '%s': %s",
        img.header.frame_id.c_str(), kTargetFrame, ex.what());
      return;
    }

    const auto & t = tf_msg.transform.translation;
    const auto & q = tf_msg.transform.rotation;
    const auto optical_to_target =
      fira_perception::RigidTransform::from_translation_quaternion(
      t.x, t.y, t.z, q.x, q.y, q.z, q.w);

    fira_perception::DepthSliceParams params;
    params.min_depth = get_parameter("min_depth").as_double();
    params.max_depth = get_parameter("max_depth").as_double();
    params.height_offset = kHeightOffset;
    params.height_tolerance = kHeightTolerance;
    params.angle_bin_deg = get_parameter("angle_bin_deg").as_double();
    params.pixel_stride = static_cast<int>(get_parameter("pixel_stride").as_int());

    const auto points = fira_perception::extract_lidar_slice(
      img.data.data(), img.data.size(),
      img.width, img.height, img.step,
      img.encoding, img.is_bigendian != 0,
      intrinsics_, optical_to_target, params);

    PointCloud2 cloud;
    cloud.header.stamp = img.header.stamp;
    cloud.header.frame_id = kTargetFrame;
    cloud.is_dense = true;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    using Field = sensor_msgs::msg::PointField;
    modifier.setPointCloud2Fields(
      4,
      "x", 1, Field::FLOAT32,
      "y", 1, Field::FLOAT32,
      "z", 1, Field::FLOAT32,
      "intensity", 1, Field::FLOAT32);
    modifier.resize(points.size());

    sensor_msgs::PointCloud2Iterator<float>
    x(cloud, "x"), y(cloud, "y"), z(cloud, "z"), intensity(cloud, "intensity");
    for (const auto & p : points) {
      *x = static_cast<float>(p.x);
      *y = static_cast<float>(p.y);
      *z = static_cast<float>(p.z);
      *intensity = static_cast<float>(std::hypot(p.x, p.y));
      ++x;
      ++y;
      ++z;
      ++intensity;
    }

    pub_->publish(cloud);
  }

  tf2_ros::Buffer tf_buffer_;
  std::map<std::string, geometry_msgs::msg::TransformStamped> static_tfs_;
  std::int64_t last_tf_ns_ = 0;
  bool has_tf_time_ = false;
  fira_perception::CameraIntrinsics intrinsics_;
  bool has_camera_info_ = false;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RealSense2Pcl>());
  rclcpp::shutdown();
  return 0;
}
