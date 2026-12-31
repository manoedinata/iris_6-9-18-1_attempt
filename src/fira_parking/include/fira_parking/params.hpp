#pragma once

#include <string>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

// Declares a double parameter with [0.0, max_value] range so rqt_reconfigure shows a slider.
inline void declare_distance(
  rclcpp::Node & node, const std::string & name, const std::string & description,
  double default_value = 0.0, double max_value = 2.0)
{
  rcl_interfaces::msg::ParameterDescriptor descriptor;
  descriptor.description = description;
  descriptor.floating_point_range.resize(1);
  descriptor.floating_point_range[0].from_value = 0.0;
  descriptor.floating_point_range[0].to_value = max_value;
  node.declare_parameter(name, default_value, descriptor);
}
