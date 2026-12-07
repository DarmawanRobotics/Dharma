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
  // path_follower_node: controller, obstacle_avoidance_node: policy.
  static const std::vector<std::string> names = {"controller", "policy"};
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
  const std::vector<std::string> & names, const std::string & selected,
  const std::vector<std::string> & choices, bool show_all)
{
  std::set<std::string> groups;
  for (const auto & name : names) {
    groups.insert(groupOf(name));
  }
  const std::set<std::string> alternatives(choices.begin(), choices.end());
  std::vector<std::string> order;
  if (groups.count("general")) {
    order.push_back("general");
  }
  if (!selected.empty() && selected != "general" && groups.count(selected)) {
    order.push_back(selected);
  }
  for (const auto & group : groups) {
    const bool listed = std::find(order.begin(), order.end(), group) != order.end();
    if (listed || (alternatives.count(group) && !show_all)) {
      continue;
    }
    order.push_back(group);
  }
  return order;
}

bool hiddenParameter(const std::string & name)
{
  return name == "use_sim_time" || name.rfind("qos_overrides.", 0) == 0;
}

}  // namespace dharma_rviz
