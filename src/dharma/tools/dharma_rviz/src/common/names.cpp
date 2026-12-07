#include "dharma_rviz/common/names.hpp"

#include <dharma_interfaces/msg/control_status.hpp>
#include <dharma_interfaces/msg/health_status.hpp>
#include <dharma_interfaces/msg/localization_status.hpp>
#include <dharma_interfaces/msg/navigation_status.hpp>
#include <dharma_interfaces/msg/odometry_status.hpp>
#include <dharma_interfaces/msg/planner_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace dharma_rviz
{

namespace
{
std::string unknown(uint8_t value) { return "UNKNOWN(" + std::to_string(value) + ")"; }

/// Look a value up in a table indexed by the enum value.
std::string lookup(const std::vector<std::string> & names, uint8_t value)
{
  return value < names.size() ? names[value] : unknown(value);
}
}  // namespace

std::string navigationStateName(uint8_t state)
{
  using M = dharma_interfaces::msg::NavigationStatus;
  static_assert(M::INACTIVE == 0 && M::FAILED == 9, "NavigationStatus enum changed");
  return lookup(
    {"INACTIVE", "JOINING", "FOLLOWING", "APPROACHING", "DWELLING", "PAUSED", "BLOCKED", "OFF_PATH",
     "GOAL_REACHED", "FAILED"},
    state);
}

std::string localizationStateName(uint8_t state)
{
  using M = dharma_interfaces::msg::LocalizationStatus;
  static_assert(M::NONE == 0 && M::UNCERTAIN == 2, "LocalizationStatus enum changed");
  return lookup({"NONE", "LOCALIZED", "UNCERTAIN"}, state);
}

std::string plannerStateName(uint8_t state)
{
  using M = dharma_interfaces::msg::PlannerStatus;
  static_assert(M::IDLE == 0 && M::CANCELLED == 6, "PlannerStatus enum changed");
  return lookup(
    {"IDLE", "PLANNING", "FOLLOWING", "REPLANNING", "ARRIVED", "FAILED", "CANCELLED"}, state);
}

std::string odometryStateName(uint8_t state)
{
  using M = dharma_interfaces::msg::OdometryStatus;
  static_assert(M::INITIALIZING == 0 && M::LOST == 3, "OdometryStatus enum changed");
  return lookup({"INITIALIZING", "OK", "DEGRADED", "LOST"}, state);
}

std::string controlModeName(uint8_t mode)
{
  using M = dharma_interfaces::msg::ControlStatus;
  static_assert(M::MODE_AUTO == 0 && M::MODE_REMOTE == 1, "ControlStatus modes changed");
  return lookup({"AUTO", "REMOTE"}, mode);
}

std::string controlModeText(
  uint8_t mode, const std::string & remote_source, const std::string & docking_source)
{
  using M = dharma_interfaces::msg::ControlStatus;
  std::string text = controlModeName(mode);
  if (mode == M::MODE_REMOTE && !remote_source.empty()) {
    text += " (" + remote_source + ")";
  } else if (mode == M::MODE_AUTO && !docking_source.empty()) {
    text += " (docking: " + docking_source + ")";
  }
  return text;
}

std::string fieldStateName(uint8_t field)
{
  using M = dharma_interfaces::msg::ControlStatus;
  static_assert(M::FIELD_OFF == 0 && M::FIELD_BLIND == 5, "ControlStatus fields changed");
  return lookup({"OFF", "CLEAR", "LIMITED", "STOP", "STALE", "BLIND"}, field);
}

std::string healthLevelName(uint8_t level)
{
  using M = dharma_interfaces::msg::HealthStatus;
  static_assert(M::OK == 0 && M::ERROR == 2, "HealthStatus levels changed");
  return lookup({"OK", "WARN", "ERROR"}, level);
}

std::string diagnosticLevelName(uint8_t level)
{
  using M = diagnostic_msgs::msg::DiagnosticStatus;
  static_assert(M::OK == 0 && M::STALE == 3, "DiagnosticStatus levels changed");
  return lookup({"OK", "WARN", "ERROR", "STALE"}, level);
}

std::string join(const std::vector<std::string> & items, const std::string & separator)
{
  std::string out;
  for (size_t i = 0; i < items.size(); ++i) {
    out += (i == 0 ? "" : separator) + items[i];
  }
  return out;
}

std::string uniqueNodeName(const std::string & base, long pid, int index)
{
  return base + "_" + std::to_string(pid) + "_" + std::to_string(index);
}

}  // namespace dharma_rviz
