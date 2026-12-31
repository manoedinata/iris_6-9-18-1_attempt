#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "fira_parking/clustering.hpp"

using sensor_msgs::msg::LaserScan;
using sensor_msgs::msg::PointCloud2;

const double default_merge_distances[2] = {0.1, 0.005};
const double default_split_distances[2] = {0.0, 0.05};

class PclClustering : public rclcpp::Node
{
public:
  PclClustering()
  : Node("pcl_clustering")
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

    pub_ = create_publisher<PointCloud2>("clusters", 10);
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

  void declare_distance(const std::string & name, const std::string & description, const double default_value = 0.0)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = description;
    descriptor.floating_point_range.resize(1);
    descriptor.floating_point_range[0].from_value = 0.0;
    descriptor.floating_point_range[0].to_value = 2.0;
    declare_parameter(name, default_value, descriptor);
  }

  SideDistances side_distances(const std::string & side)
  {
    return {get_parameter(side + "_merge_distance").as_double(),
      get_parameter(side + "_split_distance").as_double()};
  }

  void on_scan(const LaserScan & scan)
  {
    const auto points = scan_to_points(
      scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max);
    // Read every scan, so changes apply immediately.
    const auto labels = cluster_points(
      points,
      static_cast<int>(get_parameter("min_points").as_int()),
      static_cast<int>(get_parameter("min_cluster_size").as_int()),
      get_parameter("distance_metric").as_string(),
      side_distances("left"), side_distances("right"));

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

  OnSetParametersCallbackHandle::SharedPtr on_set_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PclClustering>());
  rclcpp::shutdown();
  return 0;
}
