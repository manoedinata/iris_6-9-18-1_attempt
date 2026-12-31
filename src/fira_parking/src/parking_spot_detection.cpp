#include <cmath>
#include <cstdio>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "fira_parking/params.hpp"
#include "fira_parking/parking_spot.hpp"

using sensor_msgs::msg::PointCloud2;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

const double default_spot_min_gaps[2] = {0.6, 0.5};
const double default_spot_max_gaps[2] = {1.0, 1.0};

class ParkingSpotDetection : public rclcpp::Node
{
public:
  ParkingSpotDetection()
  : Node("parking_spot_detection")
  {
    declare_distance(
      *this, "left_spot_min_gap",
      "Min edge-to-edge gap (metres) between adjacent left-side clusters "
      "(non-parallel parking); 0 turns it off",
      default_spot_min_gaps[0], 5.0);
    declare_distance(
      *this, "left_spot_max_gap",
      "Max edge-to-edge gap (metres) between adjacent left-side clusters "
      "(non-parallel parking); 0 turns it off",
      default_spot_max_gaps[0], 10.0);
    declare_distance(
      *this, "right_spot_min_gap",
      "Min edge-to-edge gap (metres) between adjacent right-side clusters "
      "(parallel parking); 0 turns it off",
      default_spot_min_gaps[1], 5.0);
    declare_distance(
      *this, "right_spot_max_gap",
      "Max edge-to-edge gap (metres) between adjacent right-side clusters "
      "(parallel parking); 0 turns it off",
      default_spot_max_gaps[1], 10.0);

    marker_pub_ = create_publisher<MarkerArray>("parking_spots", 10);
    sub_ = create_subscription<PointCloud2>(
      "clusters", 10,
      [this](const PointCloud2 & cloud) {on_clusters(cloud);});
  }

private:
  static bool has_field(const PointCloud2 & cloud, const std::string & name)
  {
    for (const auto & field : cloud.fields) {
      if (field.name == name) {
        return true;
      }
    }
    return false;
  }

  void on_clusters(const PointCloud2 & cloud)
  {
    if (!has_field(cloud, "x") || !has_field(cloud, "y") || !has_field(cloud, "intensity")) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Incoming /clusters cloud is missing x, y, or intensity fields");
      return;
    }

    std::map<int, std::vector<SpotPoint>> groups;
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x"), y(cloud, "y"),
    intensity(cloud, "intensity");
    for (; x != x.end(); ++x, ++y, ++intensity) {
      const int label = static_cast<int>(std::lround(*intensity));
      if (label > 0) {
        groups[label].push_back({static_cast<double>(*x), static_cast<double>(*y)});
      }
    }

    std::vector<ParkingCluster> clusters;
    clusters.reserve(groups.size());
    for (auto & [id, pts] : groups) {
      clusters.push_back({id, std::move(pts)});
    }

    const auto spots = detect_parking_spots(
      clusters,
      get_parameter("left_spot_min_gap").as_double(),
      get_parameter("right_spot_min_gap").as_double(),
      get_parameter("left_spot_max_gap").as_double(),
      get_parameter("right_spot_max_gap").as_double());
    publish_markers(cloud.header, spots);
  }

  void publish_markers(
    const std_msgs::msg::Header & header, const std::vector<ParkingSpot> & spots)
  {
    MarkerArray array;
    Marker clear;
    clear.header = header;
    clear.action = Marker::DELETEALL;
    array.markers.push_back(clear);

    Marker lines;
    lines.header = header;
    lines.ns = "spot_gaps";
    lines.id = 0;
    lines.type = Marker::LINE_LIST;
    lines.action = Marker::ADD;
    lines.pose.orientation.w = 1.0;
    lines.scale.x = 0.04;
    lines.color.r = 1.0F;
    lines.color.g = 1.0F;
    lines.color.b = 0.2F;
    lines.color.a = 1.0F;

    for (size_t i = 0; i < spots.size(); ++i) {
      const auto & spot = spots[i];
      const bool is_left = spot.side == ParkingSide::Left;
      const SpotPoint mid = spot.center();
      const double yaw = spot.angle();

      // Gap segment endpoints.
      geometry_msgs::msg::Point p1;
      p1.x = spot.first_point.x;
      p1.y = spot.first_point.y;
      p1.z = 0.05;
      geometry_msgs::msg::Point p2;
      p2.x = spot.second_point.x;
      p2.y = spot.second_point.y;
      p2.z = 0.05;
      lines.points.push_back(p1);
      lines.points.push_back(p2);

      // Semi-transparent box marking the detected spot.
      Marker box;
      box.header = header;
      box.ns = "spot_boxes";
      box.id = static_cast<int>(i);
      box.type = Marker::CUBE;
      box.action = Marker::ADD;
      box.pose.position.x = mid.x;
      box.pose.position.y = mid.y;
      box.pose.position.z = 0.025;
      box.pose.orientation.z = std::sin(0.5 * yaw);
      box.pose.orientation.w = std::cos(0.5 * yaw);
      box.scale.x = spot.gap;
      box.scale.y = is_left ? 0.45 : 0.25;
      box.scale.z = 0.05;
      if (is_left) {
        // Cyan for left (non-parallel) spots.
        box.color.r = 0.0F;
        box.color.g = 0.9F;
        box.color.b = 1.0F;
      } else {
        // Lime green for right (parallel) spots.
        box.color.r = 0.2F;
        box.color.g = 1.0F;
        box.color.b = 0.3F;
      }
      box.color.a = 0.35F;
      array.markers.push_back(box);

      // Floating text label with side, cluster IDs, and measured gap.
      Marker text;
      text.header = header;
      text.ns = "spot_labels";
      text.id = static_cast<int>(i);
      text.type = Marker::TEXT_VIEW_FACING;
      text.action = Marker::ADD;
      text.pose.position.x = mid.x;
      text.pose.position.y = mid.y;
      text.pose.position.z = 0.45;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.22;
      text.color.r = 1.0F;
      text.color.g = 1.0F;
      text.color.b = 1.0F;
      text.color.a = 1.0F;
      char buf[64];
      std::snprintf(
        buf, sizeof(buf), "%c %.2fm (%d-%d)",
        is_left ? 'L' : 'R', spot.gap, spot.first_cluster_id, spot.second_cluster_id);
      text.text = buf;
      array.markers.push_back(text);
    }

    if (!lines.points.empty()) {
      array.markers.push_back(lines);
    }
    marker_pub_->publish(array);
  }

  rclcpp::Publisher<MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Subscription<PointCloud2>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ParkingSpotDetection>());
  rclcpp::shutdown();
  return 0;
}
