#include "dharma_rviz/common/format.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <dharma_interfaces/msg/navigation_status.hpp>

#include "dharma_rviz/common/names.hpp"

namespace dharma_rviz
{

namespace
{
constexpr double kRadToDeg = 57.29577951308232;

std::string fixed(double value, int decimals)
{
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.*f", decimals, value);
  return buffer;
}
}  // namespace

std::string formatValue(double value, int decimals, const std::string & unit)
{
  if (!std::isfinite(value)) {
    return "--";
  }
  return fixed(value, decimals) + (unit.empty() ? "" : " " + unit);
}

std::string formatClearance(double metres)
{
  if (std::isinf(metres) && metres > 0.0) {
    return "clear";
  }
  return formatValue(metres, 2, "m");
}

std::string formatAge(double age_sec)
{
  if (!std::isfinite(age_sec) || age_sec < 0.0) {
    return "never";
  }
  if (age_sec < 60.0) {
    return std::to_string(static_cast<int>(age_sec)) + " s ago";
  }
  if (age_sec < 3600.0) {
    return std::to_string(static_cast<int>(age_sec / 60.0)) + " min ago";
  }
  return std::to_string(static_cast<int>(age_sec / 3600.0)) + " h ago";
}

int decimalsFor(double value, int min_decimals, int max_decimals)
{
  if (!std::isfinite(value)) {
    return min_decimals;
  }
  const double tolerance = 1e-12 * std::max(1.0, std::abs(value));
  for (int decimals = min_decimals; decimals < max_decimals; ++decimals) {
    const double scale = std::pow(10.0, decimals);
    if (std::abs(std::round(value * scale) / scale - value) <= tolerance) {
      return decimals;
    }
  }
  return max_decimals;
}

double stepFor(double value)
{
  const double magnitude = std::abs(value);
  if (!std::isfinite(magnitude) || magnitude == 0.0) {
    return 0.01;
  }
  const double step = std::pow(10.0, std::floor(std::log10(magnitude)) - 1.0);
  return std::clamp(step, 1e-9, 10.0);
}

double yawOf(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

std::string localizationSummary(
  uint8_t state, const std::string & source, double sigma_xy_m, double sigma_yaw_rad)
{
  std::string text = localizationStateName(state);
  if (!source.empty()) {
    text += " (" + source + ")";
  }
  if (std::isfinite(sigma_xy_m) || std::isfinite(sigma_yaw_rad)) {
    text += "  σ " + formatValue(sigma_xy_m, 2, "m") + " / " +
            formatValue(sigma_yaw_rad * kRadToDeg, 1, "°");
  }
  return text;
}

std::string navigationSummary(
  uint8_t state, uint32_t index, uint32_t count, double remaining_m,
  const std::vector<std::string> & pause_reasons)
{
  std::string text = navigationStateName(state);
  if (count > 0) {
    text += "  " + std::to_string(index) + "/" + std::to_string(count);
    if (std::isfinite(remaining_m)) {
      text += ", " + formatValue(remaining_m, 1, "m") + " left";
    }
  }
  if (!pause_reasons.empty()) {
    text += "\npaused by: " + join(pause_reasons, ", ");
  }
  return text;
}

NavigationButtons navigationButtons(bool known, uint8_t state, bool estop)
{
  using M = dharma_interfaces::msg::NavigationStatus;
  const bool active =
    known && (state == M::JOINING || state == M::FOLLOWING || state == M::APPROACHING ||
              state == M::DWELLING || state == M::BLOCKED || state == M::OFF_PATH);
  NavigationButtons buttons{};
  buttons.start = !estop;  // navigation refuses a start during an e-stop
  buttons.stop = true;     // stopping is always allowed
  buttons.pause = active;
  buttons.resume = known && state == M::PAUSED && !estop;
  return buttons;
}

}  // namespace dharma_rviz
