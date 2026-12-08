#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include <QComboBox>
#include <QWidget>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/parameter.hpp>

#include "dharma_rviz/tuning/wheel_guard.hpp"

namespace dharma_rviz
{

/// A parameter of the target node with its descriptor (from describe_parameters).
struct ParamInfo
{
  rclcpp::Parameter value;
  rcl_interfaces::msg::ParameterDescriptor descriptor;
};

/// Build the editor of a parameter: ranges, read-only and choices from the descriptor, enough
/// decimals for the value, arrays edited one item per line. on_edit runs on user edits only.
QWidget * makeEditor(const ParamInfo & info, WheelGuard * guard, std::function<void()> on_edit);

/// The value an editor shows, as a parameter of the original's name and type; empty with a
/// reason in error when the text does not parse.
std::optional<rclcpp::Parameter> readEditor(
  QWidget * editor, const rclcpp::Parameter & original, std::string & error);

/// Tooltip of a parameter: description, range, read-only.
QString describe(const ParamInfo & info);

/// A combo box of the choices showing current, added at the end when it is none of them.
QComboBox * choiceBox(const std::vector<std::string> & choices, const std::string & current);

}  // namespace dharma_rviz
