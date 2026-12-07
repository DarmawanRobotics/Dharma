#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dharma_rviz
{

/// A value with a fixed number of decimals and a unit, or "--" when it is not finite.
std::string formatValue(double value, int decimals, const std::string & unit);

/// A distance in metres, "clear" when it is infinite (ControlStatus.clearance).
std::string formatClearance(double metres);

/// An age in seconds for a staleness hint ("3 s ago", "2 min ago", "never").
std::string formatAge(double age_sec);

/// Decimals a spin box needs to show value exactly (between min_decimals and max_decimals).
int decimalsFor(double value, int min_decimals = 4, int max_decimals = 12);

/// Spin box step for a value: one tenth of its order of magnitude (0.01 for zero).
double stepFor(double value);

/// Yaw (rad) of a quaternion (x, y, z, w).
double yawOf(double x, double y, double z, double w);

/// One line for LocalizationStatus: state, source, sigma_xy (m) and sigma_yaw (deg).
std::string localizationSummary(
  uint8_t state, const std::string & source, double sigma_xy_m, double sigma_yaw_rad);

/// One line for NavigationStatus: state, progress and pause reasons.
std::string navigationSummary(
  uint8_t state, uint32_t index, uint32_t count, double remaining_m,
  const std::vector<std::string> & pause_reasons);

/// Which navigation buttons make sense for the follower state and the e-stop.
struct NavigationButtons
{
  bool start;
  bool stop;
  bool pause;
  bool resume;
};

/// Buttons for a NavigationStatus state (known: a status was received) and the e-stop.
NavigationButtons navigationButtons(bool known, uint8_t state, bool estop);

}  // namespace dharma_rviz
