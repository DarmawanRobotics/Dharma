#include "dharma_rviz/common/tones.hpp"

#include <cmath>

#include <dharma_interfaces/msg/control_status.hpp>
#include <dharma_interfaces/msg/health_status.hpp>
#include <dharma_interfaces/msg/localization_status.hpp>
#include <dharma_interfaces/msg/navigation_status.hpp>
#include <dharma_interfaces/msg/odometry_status.hpp>
#include <dharma_interfaces/msg/planner_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace dharma_rviz
{

std::string toneColor(Tone tone)
{
  switch (tone) {
    case Tone::Pending:
      return "#ffffff";
    case Tone::Good:
      return "#88ff88";
    case Tone::Info:
      return "#88bbff";
    case Tone::Busy:
      return "#ffff88";
    case Tone::Warn:
      return "#ffaa55";
    case Tone::Bad:
      return "#ff8888";
    case Tone::Stale:
      return "#777777";
    case Tone::Neutral:
    default:
      return "#cccccc";
  }
}

std::string toneStyle(Tone tone)
{
  const std::string text = tone == Tone::Stale ? "#dddddd" : "#111111";
  return "background-color: " + toneColor(tone) + "; color: " + text + "; padding: 2px;";
}

Tone replyTone(bool success) { return success ? Tone::Good : Tone::Bad; }

Tone navigationTone(uint8_t state)
{
  using M = dharma_interfaces::msg::NavigationStatus;
  switch (state) {
    case M::JOINING:
    case M::FOLLOWING:
      return Tone::Good;
    case M::GOAL_REACHED:
      return Tone::Info;
    case M::APPROACHING:
    case M::DWELLING:
    case M::PAUSED:
      return Tone::Busy;
    case M::BLOCKED:
      return Tone::Warn;
    case M::OFF_PATH:
    case M::FAILED:
      return Tone::Bad;
    default:
      return Tone::Neutral;
  }
}

Tone localizationTone(uint8_t state)
{
  using M = dharma_interfaces::msg::LocalizationStatus;
  switch (state) {
    case M::LOCALIZED:
      return Tone::Good;
    case M::UNCERTAIN:
      return Tone::Busy;
    case M::NONE:
      return Tone::Warn;
    default:
      return Tone::Neutral;
  }
}

Tone plannerTone(uint8_t state)
{
  using M = dharma_interfaces::msg::PlannerStatus;
  switch (state) {
    case M::FOLLOWING:
      return Tone::Good;
    case M::ARRIVED:
      return Tone::Info;
    case M::PLANNING:
    case M::REPLANNING:
      return Tone::Busy;
    case M::FAILED:
      return Tone::Bad;
    default:
      return Tone::Neutral;
  }
}

Tone odometryTone(uint8_t state)
{
  using M = dharma_interfaces::msg::OdometryStatus;
  switch (state) {
    case M::OK:
      return Tone::Good;
    case M::INITIALIZING:
      return Tone::Busy;
    case M::DEGRADED:
      return Tone::Warn;
    case M::LOST:
      return Tone::Bad;
    default:
      return Tone::Neutral;
  }
}

Tone fieldTone(uint8_t field)
{
  using M = dharma_interfaces::msg::ControlStatus;
  switch (field) {
    case M::FIELD_CLEAR:
      return Tone::Good;
    case M::FIELD_LIMITED:
      return Tone::Busy;
    case M::FIELD_BLIND:
      return Tone::Warn;
    case M::FIELD_STOP:
    case M::FIELD_STALE:
      return Tone::Bad;
    default:
      return Tone::Neutral;
  }
}

Tone healthTone(uint8_t level)
{
  using M = dharma_interfaces::msg::HealthStatus;
  switch (level) {
    case M::OK:
      return Tone::Good;
    case M::WARN:
      return Tone::Busy;
    case M::ERROR:
      return Tone::Bad;
    default:
      return Tone::Neutral;
  }
}

Tone diagnosticTone(uint8_t level)
{
  using M = diagnostic_msgs::msg::DiagnosticStatus;
  switch (level) {
    case M::OK:
      return Tone::Good;
    case M::WARN:
      return Tone::Busy;
    case M::ERROR:
      return Tone::Bad;
    case M::STALE:
      return Tone::Warn;
    default:
      return Tone::Neutral;
  }
}

Tone batteryTone(double fraction)
{
  if (!std::isfinite(fraction)) {
    return Tone::Neutral;
  }
  return fraction < 0.2 ? Tone::Bad : fraction < 0.4 ? Tone::Warn : Tone::Good;
}

Tone temperatureTone(double celsius)
{
  if (!std::isfinite(celsius)) {
    return Tone::Neutral;
  }
  return celsius > 70.0 ? Tone::Bad : celsius > 55.0 ? Tone::Warn : Tone::Good;
}

}  // namespace dharma_rviz
