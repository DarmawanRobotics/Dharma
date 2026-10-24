#pragma once

#include <string>
#include <vector>

namespace dharma_rviz
{

/// Group of a parameter: the prefix before the first dot, "general" without one.
std::string groupOf(const std::string & name);

/// Label of a parameter inside its group (the name without the group prefix).
std::string labelOf(const std::string & name);

/// Parameters that choose an implementation whose settings live in "<choice>." sections.
const std::vector<std::string> & selectorNames();

/// Choices of a selector: the descriptor's choices, else the known implementations of the stack.
std::vector<std::string> selectorChoices(
  const std::string & selector, const std::vector<std::string> & described_choices);

/// Groups to show, in order: general, the selected implementation, then the rest; the other
/// implementations' groups only when show_all is set.
std::vector<std::string> visibleGroups(
  const std::vector<std::string> & names, const std::string & selected,
  const std::vector<std::string> & choices, bool show_all);

/// True for parameters the tuning panel never shows (use_sim_time, qos_overrides.*).
bool hiddenParameter(const std::string & name);

}  // namespace dharma_rviz
