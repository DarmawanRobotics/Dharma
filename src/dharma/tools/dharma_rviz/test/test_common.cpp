#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include <dharma_interfaces/msg/control_status.hpp>
#include <dharma_interfaces/msg/localization_status.hpp>
#include <dharma_interfaces/msg/navigation_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/names.hpp"
#include "dharma_rviz/common/params.hpp"
#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/common/tones.hpp"
#include "dharma_rviz/common/yaml.hpp"

using dharma_interfaces::msg::ControlStatus;
using dharma_interfaces::msg::LocalizationStatus;
using dharma_interfaces::msg::NavigationStatus;
using Diag = diagnostic_msgs::msg::DiagnosticStatus;

namespace dharma_rviz
{

TEST(Names, EnumNamesFollowTheMessages)
{
  EXPECT_EQ(navigationStateName(NavigationStatus::INACTIVE), "INACTIVE");
  EXPECT_EQ(navigationStateName(NavigationStatus::GOAL_REACHED), "GOAL_REACHED");
  EXPECT_EQ(navigationStateName(NavigationStatus::FAILED), "FAILED");
  EXPECT_EQ(navigationStateName(42), "UNKNOWN(42)");
  EXPECT_EQ(localizationStateName(LocalizationStatus::UNCERTAIN), "UNCERTAIN");
  EXPECT_EQ(controlModeName(ControlStatus::MODE_REMOTE), "REMOTE");
  EXPECT_EQ(fieldStateName(ControlStatus::FIELD_BLIND), "BLIND");
  EXPECT_EQ(fieldStateName(ControlStatus::FIELD_LIMITED), "LIMITED");
  EXPECT_EQ(healthLevelName(2), "ERROR");
  EXPECT_EQ(diagnosticLevelName(Diag::STALE), "STALE");
  EXPECT_EQ(plannerStateName(4), "ARRIVED");
  EXPECT_EQ(odometryStateName(3), "LOST");
}

TEST(Names, ControlModeTextNamesWhoDrives)
{
  EXPECT_EQ(controlModeText(ControlStatus::MODE_AUTO, "", ""), "AUTO");
  EXPECT_EQ(controlModeText(ControlStatus::MODE_AUTO, "", "docking"), "AUTO (docking: docking)");
  EXPECT_EQ(controlModeText(ControlStatus::MODE_REMOTE, "joy", ""), "REMOTE (joy)");
  EXPECT_EQ(controlModeText(ControlStatus::MODE_REMOTE, "", ""), "REMOTE");
  // The docking source only drives in AUTO; a stale value in REMOTE is not shown.
  EXPECT_EQ(controlModeText(ControlStatus::MODE_REMOTE, "joy", "docking"), "REMOTE (joy)");
}

TEST(Names, JoinKeepsEmptyItems)
{
  EXPECT_EQ(join({}, ", "), "");
  EXPECT_EQ(join({"a"}, ", "), "a");
  EXPECT_EQ(join({"", "b"}, ","), ",b");
}

// Finding #10: every panel instance gets its own node name.
TEST(Names, UniqueNodeNamesPerInstance)
{
  const auto first = uniqueNodeName("dharma_rviz_mission", 1234, 0);
  const auto second = uniqueNodeName("dharma_rviz_mission", 1234, 1);
  EXPECT_NE(first, second);
  EXPECT_EQ(first, "dharma_rviz_mission_1234_0");
}

TEST(Tones, StatesMapToColours)
{
  EXPECT_EQ(navigationTone(NavigationStatus::FOLLOWING), Tone::Good);
  EXPECT_EQ(navigationTone(NavigationStatus::FAILED), Tone::Bad);
  EXPECT_EQ(fieldTone(ControlStatus::FIELD_STOP), Tone::Bad);
  EXPECT_EQ(fieldTone(ControlStatus::FIELD_CLEAR), Tone::Good);
  EXPECT_EQ(localizationTone(LocalizationStatus::NONE), Tone::Warn);
  EXPECT_EQ(odometryTone(3), Tone::Bad);
  EXPECT_EQ(batteryTone(0.1), Tone::Bad);
  EXPECT_EQ(batteryTone(0.3), Tone::Warn);
  EXPECT_EQ(batteryTone(std::nan("")), Tone::Neutral);
  EXPECT_EQ(temperatureTone(80.0), Tone::Bad);
  EXPECT_NE(toneStyle(Tone::Stale).find(toneColor(Tone::Stale)), std::string::npos);
}

// Finding #16: values go stale after the timeout.
TEST(Staleness, GoesStaleAfterTimeout)
{
  Staleness staleness(3.0);
  EXPECT_FALSE(staleness.seen());
  EXPECT_TRUE(staleness.stale(0.0));
  EXPECT_FALSE(staleness.age(0.0).has_value());
  staleness.touch(10.0);
  EXPECT_FALSE(staleness.stale(12.9));
  EXPECT_TRUE(staleness.stale(13.1));
  EXPECT_DOUBLE_EQ(*staleness.age(12.0), 2.0);
}

// Finding #16: diagnostics show the worst status of all, not the first one.
TEST(Diagnostics, WorstOfAllFreshStatuses)
{
  DiagnosticsBoard board(3.0);
  EXPECT_FALSE(board.worst(0.0).has_value());
  board.update("driver", Diag::OK, "fine", 0.0);
  board.update("lidar", Diag::ERROR, "no data", 0.0);
  board.update("imu", Diag::WARN, "noisy", 0.0);
  board.update("odom", Diag::STALE, "old", 0.0);
  ASSERT_TRUE(board.worst(1.0).has_value());
  EXPECT_EQ(board.worst(1.0)->name, "lidar");
  EXPECT_EQ(board.problems(1.0), 3);
  EXPECT_EQ(board.fresh(1.0), 4);

  board.update("lidar", Diag::OK, "back", 1.0);
  EXPECT_EQ(board.worst(2.0)->name, "odom");  // STALE ranks above WARN
  // Statuses that stopped arriving drop out.
  board.update("driver", Diag::OK, "fine", 5.0);
  board.update("lidar", Diag::OK, "fine", 5.0);
  EXPECT_EQ(board.worst(5.0)->level, Diag::OK);
  EXPECT_EQ(board.fresh(5.0), 2);
  EXPECT_FALSE(board.worst(100.0).has_value());
}

TEST(Format, Values)
{
  EXPECT_EQ(formatValue(1.234, 1, "V"), "1.2 V");
  EXPECT_EQ(formatValue(std::nan(""), 1, "V"), "--");
  EXPECT_EQ(formatValue(2.0, 0, ""), "2");
  EXPECT_EQ(formatClearance(std::numeric_limits<double>::infinity()), "clear");
  EXPECT_EQ(formatClearance(0.5), "0.50 m");
  EXPECT_EQ(formatAge(4.2), "4 s ago");
  EXPECT_EQ(formatAge(125.0), "2 min ago");
  EXPECT_EQ(formatAge(-1.0), "never");
}

// Finding #15: spin boxes show small values exactly, and step in their own magnitude.
TEST(Format, DecimalsAndSteps)
{
  EXPECT_EQ(decimalsFor(0.5), 4);
  EXPECT_EQ(decimalsFor(0.00001), 5);
  EXPECT_EQ(decimalsFor(0.000012345), 9);
  EXPECT_EQ(decimalsFor(1.0 / 3.0), 12);
  EXPECT_DOUBLE_EQ(stepFor(5.0), 0.1);
  EXPECT_DOUBLE_EQ(stepFor(0.5), 0.01);
  EXPECT_DOUBLE_EQ(stepFor(0.00001), 0.000001);
  EXPECT_DOUBLE_EQ(stepFor(0.0), 0.01);
  EXPECT_DOUBLE_EQ(stepFor(1e6), 10.0);
}

TEST(Format, YawOfQuaternion)
{
  EXPECT_NEAR(yawOf(0.0, 0.0, 0.0, 1.0), 0.0, 1e-12);
  EXPECT_NEAR(yawOf(0.0, 0.0, std::sin(0.5), std::cos(0.5)), 1.0, 1e-12);
  EXPECT_NEAR(yawOf(0.0, 0.0, 1.0, 0.0), M_PI, 1e-12);
}

TEST(Format, LocalizationSummary)
{
  const auto text = localizationSummary(LocalizationStatus::LOCALIZED, "tag:tag36h11:3", 0.05, 0.0);
  EXPECT_NE(text.find("LOCALIZED (tag:tag36h11:3)"), std::string::npos);
  EXPECT_NE(text.find("0.05 m"), std::string::npos);
  EXPECT_EQ(localizationSummary(LocalizationStatus::NONE, "", std::nan(""), std::nan("")), "NONE");
}

TEST(Format, NavigationSummaryShowsPauseReasons)
{
  const auto text = navigationSummary(NavigationStatus::PAUSED, 3, 10, 4.24, {"operator", "estop"});
  EXPECT_NE(text.find("PAUSED  3/10, 4.2 m left"), std::string::npos);
  EXPECT_NE(text.find("paused by: operator, estop"), std::string::npos);
  EXPECT_EQ(navigationSummary(NavigationStatus::INACTIVE, 0, 0, 0.0, {}), "INACTIVE");
}

// Finding #11: Start is disabled during an e-stop; Stop is always available.
TEST(Format, NavigationButtonsFollowStateAndEstop)
{
  auto buttons = navigationButtons(true, NavigationStatus::FOLLOWING, false);
  EXPECT_TRUE(buttons.start);
  EXPECT_TRUE(buttons.pause);
  EXPECT_FALSE(buttons.resume);
  buttons = navigationButtons(true, NavigationStatus::INACTIVE, true);
  EXPECT_FALSE(buttons.start);
  EXPECT_TRUE(buttons.stop);
  buttons = navigationButtons(true, NavigationStatus::PAUSED, false);
  EXPECT_TRUE(buttons.resume);
  EXPECT_FALSE(buttons.pause);
  EXPECT_FALSE(navigationButtons(true, NavigationStatus::PAUSED, true).resume);
  buttons = navigationButtons(false, 0, false);
  EXPECT_TRUE(buttons.start);
  EXPECT_TRUE(buttons.stop);
  EXPECT_FALSE(buttons.pause);
}

// Finding #15: YAML export keeps full precision and the double type.
TEST(Yaml, DoublesRoundTrip)
{
  for (double value : {0.1, 1.0 / 3.0, 1e-5, 0.000012345, 123456.789, -2.5, 1e20, 0.0}) {
    const std::string text = yamlDouble(value);
    EXPECT_EQ(std::strtod(text.c_str(), nullptr), value) << text;
    EXPECT_NE(text.find('.'), std::string::npos) << text;
  }
  EXPECT_EQ(yamlDouble(0.1), "0.1");
  EXPECT_EQ(yamlDouble(2.0), "2.0");
  EXPECT_EQ(yamlDouble(1e-5), "1.0e-05");
  EXPECT_EQ(yamlDouble(std::numeric_limits<double>::infinity()), ".inf");
  EXPECT_EQ(yamlDouble(std::nan("")), ".nan");
}

TEST(Yaml, StringsAndLists)
{
  EXPECT_EQ(yamlString("a \"b\" \\c"), "\"a \\\"b\\\" \\\\c\"");
  EXPECT_EQ(yamlList({}), "[]");
  EXPECT_EQ(yamlList({yamlString("a, b"), yamlString("c")}), "[\"a, b\", \"c\"]");
}

TEST(Yaml, ChoicesFromDescriptions)
{
  EXPECT_EQ(
    parseChoices("how to pass obstacles (path_shift | heading)"),
    (std::vector<std::string>{"path_shift", "heading"}));
  EXPECT_TRUE(parseChoices("path controller (dharma.controllers)").empty());
  EXPECT_EQ(
    parseChoices("path controller (dharma.controllers) (\"\" | pid | lqr)"),
    (std::vector<std::string>{"", "pid", "lqr"}));
  EXPECT_TRUE(parseChoices("broken ( | pid)").empty());
  EXPECT_TRUE(parseChoices("speed [m/s]").empty());
  EXPECT_TRUE(parseChoices("").empty());
}

// Finding #15: string arrays are edited one item per line, commas stay inside items.
TEST(Yaml, ListLines)
{
  EXPECT_EQ(splitLines("a, b\n  c \n\n"), (std::vector<std::string>{"a, b", "c"}));
  EXPECT_TRUE(splitLines("").empty());
}

TEST(Yaml, ParseScalars)
{
  EXPECT_DOUBLE_EQ(*parseDouble(" 1.5 "), 1.5);
  EXPECT_FALSE(parseDouble("1.5x").has_value());
  EXPECT_FALSE(parseDouble("").has_value());
  EXPECT_EQ(*parseInteger("-42"), -42);
  EXPECT_FALSE(parseInteger("4.2").has_value());
  EXPECT_TRUE(*parseBool("true"));
  EXPECT_FALSE(*parseBool("false"));
  EXPECT_FALSE(parseBool("yes").has_value());
}

TEST(Params, GroupsAndLabels)
{
  EXPECT_EQ(groupOf("speed.max_vx"), "speed");
  EXPECT_EQ(groupOf("controller"), "general");
  EXPECT_EQ(labelOf("speed.limits.max"), "limits.max");
  EXPECT_EQ(labelOf("markers"), "markers");
  EXPECT_TRUE(hiddenParameter("use_sim_time"));
  EXPECT_TRUE(hiddenParameter("qos_overrides./tf.publisher.depth"));
  EXPECT_FALSE(hiddenParameter("speed.max_vx"));
}

TEST(Params, SelectorChoices)
{
  EXPECT_EQ(selectorChoices("policy", {}).size(), 4u);
  EXPECT_EQ(selectorChoices("controller", {"a", "b"}), (std::vector<std::string>{"a", "b"}));
  EXPECT_TRUE(selectorChoices("other", {}).empty());
}

TEST(Params, VisibleGroupsHideOtherImplementations)
{
  const std::vector<std::string> names = {"controller", "markers",        "speed.max",
                                          "pid.kp",     "holonomic.gain", "mppi.samples"};
  const auto choices = selectorChoices("controller", {});
  EXPECT_EQ(
    visibleGroups(names, {{"pid", choices}}, false),
    (std::vector<std::string>{"general", "pid", "speed"}));
  EXPECT_EQ(
    visibleGroups(names, {{"pid", choices}}, true),
    (std::vector<std::string>{"general", "pid", "holonomic", "mppi", "speed"}));
  EXPECT_EQ(visibleGroups({"a", "b.c"}, {}, false), (std::vector<std::string>{"general", "b"}));
  // empty: the node picks the implementation itself, so none of them is hidden
  EXPECT_EQ(
    visibleGroups(names, {{"", choices}}, false),
    (std::vector<std::string>{"general", "holonomic", "mppi", "pid", "speed"}));
}

// path_follower_node has two selectors: each shows its own selected section.
TEST(Params, VisibleGroupsOfTwoSelectors)
{
  const std::vector<std::string> names = {"controller",   "avoidance_mode", "pid.kp",
                                          "mppi.samples", "gap.clearance",  "path_shift.gap"};
  const std::vector<std::string> modes = {"", "gap", "off", "path_shift", "reactive"};
  const auto controllers = selectorChoices("controller", {});
  EXPECT_EQ(
    visibleGroups(names, {{"pid", controllers}, {"gap", modes}}, false),
    (std::vector<std::string>{"general", "pid", "gap"}));
  EXPECT_EQ(
    visibleGroups(names, {{"mppi", controllers}, {"", modes}}, false),
    (std::vector<std::string>{"general", "mppi", "gap", "path_shift"}));
  EXPECT_EQ(selectorNames(), (std::vector<std::string>{"controller", "avoidance_mode", "policy"}));
}

}  // namespace dharma_rviz
