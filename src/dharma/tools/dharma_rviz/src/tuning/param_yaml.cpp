#include "dharma_rviz/tuning/param_yaml.hpp"

#include "dharma_rviz/common/yaml.hpp"

namespace dharma_rviz
{

std::string yamlValue(const rclcpp::Parameter & param)
{
  using Type = rclcpp::ParameterType;
  std::vector<std::string> items;
  switch (param.get_type()) {
    case Type::PARAMETER_BOOL:
      return param.as_bool() ? "true" : "false";
    case Type::PARAMETER_INTEGER:
      return std::to_string(param.as_int());
    case Type::PARAMETER_DOUBLE:
      return yamlDouble(param.as_double());
    case Type::PARAMETER_STRING:
      return yamlString(param.as_string());
    case Type::PARAMETER_BOOL_ARRAY:
      for (bool item : param.as_bool_array()) {
        items.push_back(item ? "true" : "false");
      }
      return yamlList(items);
    case Type::PARAMETER_INTEGER_ARRAY:
      for (int64_t item : param.as_integer_array()) {
        items.push_back(std::to_string(item));
      }
      return yamlList(items);
    case Type::PARAMETER_DOUBLE_ARRAY:
      for (double item : param.as_double_array()) {
        items.push_back(yamlDouble(item));
      }
      return yamlList(items);
    case Type::PARAMETER_STRING_ARRAY:
      for (const auto & item : param.as_string_array()) {
        items.push_back(yamlString(item));
      }
      return yamlList(items);
    default:
      return param.value_to_string();
  }
}

std::string parametersYaml(
  const std::string & node_name, const std::vector<rclcpp::Parameter> & params)
{
  std::string out = node_name + ":\n  ros__parameters:\n";
  for (const auto & param : params) {
    out += "    " + param.get_name() + ": " + yamlValue(param) + "\n";
  }
  return out;
}

}  // namespace dharma_rviz
