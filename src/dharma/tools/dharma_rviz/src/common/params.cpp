#include "dharma_rviz/common/params.hpp"

#include <algorithm>
#include <map>
#include <set>

namespace dharma_rviz
{

std::string groupOf(const std::string & name)
{
  const auto dot = name.find('.');
  return dot == std::string::npos ? "general" : name.substr(0, dot);
}

std::string labelOf(const std::string & name)
{
  const auto dot = name.find('.');
  return dot == std::string::npos ? name : name.substr(dot + 1);
}

const std::vector<std::string> & selectorNames()
{
  // path_follower_node: controller, avoidance_mode; obstacle_avoidance_node: policy.
  static const std::vector<std::string> names = {"controller", "avoidance_mode", "policy"};
  return names;
}

std::vector<std::string> selectorChoices(
  const std::string & selector, const std::vector<std::string> & described_choices)
{
  if (!described_choices.empty()) {
    return described_choices;
  }
  static const std::map<std::string, std::vector<std::string>> known = {
    {"controller", {"holonomic", "pure_pursuit", "pid", "mppi", "lqr", "stanley"}},
    {"policy", {"braitenberg", "vfh", "potential_field", "follow_gap"}},
  };
  const auto it = known.find(selector);
  return it == known.end() ? std::vector<std::string>{} : it->second;
}

std::vector<std::string> visibleGroups(
  const std::vector<std::string> & names, const std::vector<Selection> & selections,
  bool show_all)
{
  std::set<std::string> groups;
  for (const auto & name : names) {
    groups.insert(groupOf(name));
  }
  std::set<std::string> hidden;
  std::vector<std::string> order;
  if (groups.count("general")) {
    order.push_back("general");
  }
  for (const auto & selection : selections) {
    const std::string & selected = selection.selected;
    if (!selected.empty() && selected != "general" && groups.count(selected)) {
      if (std::find(order.begin(), order.end(), selected) == order.end()) {
        order.push_back(selected);
      }
    }
    if (!show_all && !selected.empty()) {
      hidden.insert(selection.choices.begin(), selection.choices.end());
    }
  }
  for (const auto & group : groups) {
    const bool listed = std::find(order.begin(), order.end(), group) != order.end();
    if (!listed && !hidden.count(group)) {
      order.push_back(group);
    }
  }
  return order;
}

bool hiddenParameter(const std::string & name)
{
  return name == "use_sim_time" || name.rfind("qos_overrides.", 0) == 0;
}

}  // namespace dharma_rviz
