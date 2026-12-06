#pragma once

#include <cstdint>  // before the ROS headers: their generated messages need it (GCC 15)
#include <string>
#include <vector>

#include <rclcpp/parameter.hpp>

namespace dharma_rviz
{

/// One parameter value for a ROS 2 parameter file (doubles at full precision).
std::string yamlValue(const rclcpp::Parameter & param);

/// A parameter file for one node: "<node>:\n  ros__parameters:\n    <name>: <value>"; node is
/// the fully qualified name ("/robot/planner_node") so the file matches under a namespace.
std::string parametersYaml(
  const std::string & node_name, const std::vector<rclcpp::Parameter> & params);

}  // namespace dharma_rviz
