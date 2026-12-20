#pragma once

#include <string>
#include <rclcpp/rclcpp.hpp>

// The only parameter helper used by the simulator's private ROGMap build.
namespace nav2_util
{
template<typename NodeT>
void declare_parameter_if_not_declared(
  const NodeT & node, const std::string & name, const rclcpp::ParameterValue & value)
{
  if (!node->has_parameter(name)) {
    node->declare_parameter(name, value);
  }
}
}
