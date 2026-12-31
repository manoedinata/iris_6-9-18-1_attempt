#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "fira_parking/clustering.hpp"

using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

const double default_merge_distances[2] = {0.1, 0.005};
const double default_split_distances[2] = {0.0, 0.05};
const double default_roi_lateral_distance = 1.5;
const double default_roi_longitudinal_distance = 0.0;

class PclClustering : public rclcpp::Node
{
public:
  PclClustering()
  : Node("pcl_clustering"),
    tf_buffer_(get_clock())
  {
    // Registered before the declarations, so it also checks startup overrides.
    on_set_ = add_on_set_parameters_callback(
      [](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "distance_metric" &&
          p.as_string() != "Euclidean" && p.as_string() != "Manhattan")
          {
            result.successful = false;
            result.reason = "distance_metric must be Euclidean or Manhattan";
          } else if (p.get_name() == "odom_frame" && p.as_string().empty()) {
            result.successful = false;
            result.reason = "odom_frame must not be empty";
          }
        }
        return result;
      });

    declare_int("min_points", 5, 1, 50, "Neighbours (incl. self) for core distance");
    declare_int("min_cluster_size", 5, 2, 200, "Smallest group of points kept as a cluster");
    rcl_interfaces::msg::ParameterDescriptor metric;
    metric.description = "Euclidean or Manhattan";
    declare_parameter("distance_metric", "Euclidean", metric);

    const std::vector<std::string> sides = {"left", "right"};
    for (std::size_t idx = 0; idx < sides.size(); ++idx) {
      const auto& side = sides[idx];
      declare_distance(
        side + "_merge_distance", "Clusters closer than this (metres) become one; 0 turns it off", default_merge_distances[idx]);
      declare_distance(
        side + "_split_distance", "A cluster with a wider gap (metres) is cut; 0 turns it off", default_split_distances[idx]);
    }

    declare_distance(
      "roi_longitudinal_distance",
      "Max forward/backward distance (|x|, metres) to keep from scan; 0 turns it off",
      default_roi_longitudinal_distance, 20.0);
    declare_distance(
      "roi_lateral_distance",
      "Max left/right distance (|y|, metres) to keep from scan; 0 turns it off",
      default_roi_lateral_distance, 20.0);

    rcl_interfaces::msg::ParameterDescriptor odom_desc;
    odom_desc.description = "Fixed frame used to track cluster IDs across scans";
    declare_parameter("odom_frame", "odom", odom_desc);
    declare_distance(
      "track_match_distance",
      "Max centroid shift (metres) in odom frame to keep a cluster ID; 0 turns tracking off",
      0.5, 5.0);
    declare_int(
      "track_max_missed", 5, 0, 100, "Scans a lost cluster keeps its ID before being released");

    // Subscribe to /tf as best_effort: reliable /tf stalls while camera images are streaming.
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100).best_effort(),
      [this](const tf2_msgs::msg::TFMessage & msg) {
        for (const auto & tf : msg.transforms) {
          tf_buffer_.setTransform(tf, "tf_listener", false);
        }
      });
    tf_static_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](const tf2_msgs::msg::TFMessage & msg) {
        for (const auto & tf : msg.transforms) {
          tf_buffer_.setTransform(tf, "tf_listener", true);
        }
      });

    pub_ = create_publisher<PointCloud2>("clusters", 10);
    marker_pub_ = create_publisher<MarkerArray>("cluster_tracks", 10);
    sub_ = create_subscription<LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](const LaserScan & scan) {on_scan(scan);});
  }

private:
  // The range makes rqt_reconfigure show a slider and rejects values outside it.
  void declare_int(
    const std::string & name, int value, int min, int max, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.integer_range.resize(1);
    descriptor.integer_range[0].from_value = min;
    descriptor.integer_range[0].to_value = max;
    descriptor.integer_range[0].step = 1;
    declare_parameter(name, value, descriptor);
  }

  // 0xRRGGBB. Noise is grey; colours repeat after 10 clusters.
  static uint32_t color_of(int label)
  {
    static constexpr uint32_t palette[] = {
      0xe6194b, 0x3cb44b, 0xffe119, 0x4363d8, 0xf58231,
      0x911eb4, 0x42d4f4, 0xf032e6, 0xffffff, 0x9a6324};
    return label < 1 ? 0x666666 : palette[(label - 1) % 10];
  }

  void declare_distance(
    const std::string & name, const std::string & description,
    const double default_value = 0.0, const double max_value = 2.0)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.floating_point_range.resize(1);
    descriptor.floating_point_range[0].from_value = 0.0;
    descriptor.floating_point_range[0].to_value = max_value;
    declare_parameter(name, default_value, descriptor);
  }

  static std::vector<std::vector<double>> transform_points(
    const std::vector<std::vector<double>> & points,
    const geometry_msgs::msg::TransformStamped & tf)
  {
    const auto & t = tf.transform.translation;
    const auto & q = tf.transform.rotation;
    // 2D slice of the 3x3 rotation matrix from quaternion (handles roll/pitch e.g. inverted LiDAR).
    const double r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    const double r01 = 2.0 * (q.x * q.y - q.z * q.w);
    const double r10 = 2.0 * (q.x * q.y + q.z * q.w);
    const double r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);

    std::vector<std::vector<double>> out;
    out.reserve(points.size());
    for (const auto & p : points) {
      out.push_back({t.x + r00 * p[0] + r01 * p[1], t.y + r10 * p[0] + r11 * p[1]});
    }
    return out;
  }

  SideDistances side_distances(const std::string & side)
  {
    return {get_parameter(side + "_merge_distance").as_double(),
      get_parameter(side + "_split_distance").as_double()};
  }

  void on_scan(const LaserScan & scan)
  {
    // Read every scan, so changes apply immediately.
    const auto points = scan_to_points(
      scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
      get_parameter("roi_longitudinal_distance").as_double(),
      get_parameter("roi_lateral_distance").as_double());
    auto labels = cluster_points(
      points,
      static_cast<int>(get_parameter("min_points").as_int()),
      static_cast<int>(get_parameter("min_cluster_size").as_int()),
      get_parameter("distance_metric").as_string(),
      side_distances("left"), side_distances("right"));

    const std::string odom_frame = get_parameter("odom_frame").as_string();
    const double match_distance = get_parameter("track_match_distance").as_double();
    const int max_missed = static_cast<int>(get_parameter("track_max_missed").as_int());
    if (odom_frame != last_odom_frame_) {
      tracker_.reset();
      last_odom_frame_ = odom_frame;
    }
    if (match_distance <= 0.0) {
      tracker_.reset();
      publish_track_markers(odom_frame, scan.header.stamp);
    } else if (points.empty()) {
      tracker_.update({}, {}, match_distance, max_missed);
      publish_track_markers(odom_frame, scan.header.stamp);
    } else {
      try {
        const tf2::TimePoint stamp(
          std::chrono::seconds(scan.header.stamp.sec) +
          std::chrono::nanoseconds(scan.header.stamp.nanosec));
        geometry_msgs::msg::TransformStamped tf;
        try {
          tf = tf_buffer_.lookupTransform(odom_frame, scan.header.frame_id, stamp);
        } catch (const tf2::TransformException &) {
          // Fall back to latest available transform if scan stamp is slightly ahead of /tf.
          tf = tf_buffer_.lookupTransform(odom_frame, scan.header.frame_id, tf2::TimePointZero);
        }
        labels = tracker_.update(transform_points(points, tf), labels, match_distance, max_missed);
        publish_track_markers(odom_frame, scan.header.stamp);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "No TF from '%s' to '%s' for cluster tracking: %s",
          scan.header.frame_id.c_str(), odom_frame.c_str(), ex.what());
      }
    }

    PointCloud2 cloud;
    cloud.header = scan.header;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    using Field = sensor_msgs::msg::PointField;
    modifier.setPointCloud2Fields(
      5, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
      "z", 1, Field::FLOAT32, "intensity", 1, Field::FLOAT32, "rgb", 1, Field::UINT32);
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z"),
    label(cloud, "intensity");
    sensor_msgs::PointCloud2Iterator<uint32_t> rgb(cloud, "rgb");
    for (size_t i = 0; i < points.size(); ++i, ++x, ++y, ++z, ++label, ++rgb) {
      *x = static_cast<float>(points[i][0]);
      *y = static_cast<float>(points[i][1]);
      *z = 0.0F;
      *label = static_cast<float>(labels[i]);
      *rgb = color_of(labels[i]);
    }
    pub_->publish(cloud);
  }

  void publish_track_markers(
    const std::string & odom_frame, const builtin_interfaces::msg::Time & stamp)
  {
    MarkerArray array;
    Marker clear;
    clear.header.frame_id = odom_frame;
    clear.header.stamp = stamp;
    clear.action = Marker::DELETEALL;
    array.markers.push_back(clear);

    for (const auto & track : tracker_.tracks()) {
      const uint32_t c = color_of(track.id);
      const float alpha = track.missed_scans == 0 ? 1.0F : 0.4F;

      Marker sphere;
      sphere.header.frame_id = odom_frame;
      sphere.header.stamp = stamp;
      sphere.ns = "cluster_centroids";
      sphere.id = track.id;
      sphere.type = Marker::SPHERE;
      sphere.action = Marker::ADD;
      sphere.pose.position.x = track.centroid.x;
      sphere.pose.position.y = track.centroid.y;
      sphere.pose.position.z = 0.1;
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = 0.15;
      sphere.scale.y = 0.15;
      sphere.scale.z = 0.15;
      sphere.color.r = static_cast<float>((c >> 16) & 0xff) / 255.0F;
      sphere.color.g = static_cast<float>((c >> 8) & 0xff) / 255.0F;
      sphere.color.b = static_cast<float>(c & 0xff) / 255.0F;
      sphere.color.a = alpha;
      array.markers.push_back(sphere);

      Marker text;
      text.header.frame_id = odom_frame;
      text.header.stamp = stamp;
      text.ns = "cluster_ids";
      text.id = track.id;
      text.type = Marker::TEXT_VIEW_FACING;
      text.action = Marker::ADD;
      text.pose.position.x = track.centroid.x;
      text.pose.position.y = track.centroid.y;
      text.pose.position.z = 0.35;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.25;
      text.color.r = 1.0F;
      text.color.g = 1.0F;
      text.color.b = 1.0F;
      text.color.a = alpha;
      text.text = std::to_string(track.id);
      array.markers.push_back(text);
    }
    marker_pub_->publish(array);
  }

  OnSetParametersCallbackHandle::SharedPtr on_set_;
  tf2_ros::Buffer tf_buffer_;
  ClusterTracker tracker_;
  std::string last_odom_frame_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_sub_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PclClustering>());
  rclcpp::shutdown();
  return 0;
}
