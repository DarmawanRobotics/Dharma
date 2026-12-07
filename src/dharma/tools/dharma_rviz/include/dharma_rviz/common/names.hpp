#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dharma_rviz
{

/// Name of a NavigationStatus state ("UNKNOWN(n)" for values outside the enum).
std::string navigationStateName(uint8_t state);

/// Name of a LocalizationStatus state.
std::string localizationStateName(uint8_t state);

/// Name of a PlannerStatus state.
std::string plannerStateName(uint8_t state);

/// Name of an OdometryStatus state.
std::string odometryStateName(uint8_t state);

/// Name of a ControlStatus mode ("AUTO", "REMOTE").
std::string controlModeName(uint8_t mode);

/// ControlStatus mode with who drives: "REMOTE (joy)", "AUTO (docking: docking)".
std::string controlModeText(
  uint8_t mode, const std::string & remote_source, const std::string & docking_source);

/// Name of a ControlStatus protective field state.
std::string fieldStateName(uint8_t field);

/// Name of a HealthStatus level.
std::string healthLevelName(uint8_t level);

/// Name of a diagnostic_msgs DiagnosticStatus level.
std::string diagnosticLevelName(uint8_t level);

/// Join items with a separator ("" for an empty list).
std::string join(const std::vector<std::string> & items, const std::string & separator);

/// Unique ROS node name for one panel instance: "<base>_<pid>_<index>".
std::string uniqueNodeName(const std::string & base, long pid, int index);

}  // namespace dharma_rviz
