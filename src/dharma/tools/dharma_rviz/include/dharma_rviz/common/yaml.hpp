#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace dharma_rviz
{

/// A double for a ROS 2 parameter file: the shortest text that reads back to the same value,
/// always typed as a double (".0" added to integral values; .inf / .nan for non-finite).
std::string yamlDouble(double value);

/// A double-quoted YAML string.
std::string yamlString(const std::string & value);

/// A YAML flow sequence of already serialised items: "[a, b]".
std::string yamlList(const std::vector<std::string> & items);

/// Choices listed at the end of a parameter description, "doc (a | b | c)" -> {a, b, c};
/// a choice written "" is the empty string.
std::vector<std::string> parseChoices(const std::string & description);

/// Lines of a list editor, trimmed; empty lines are dropped.
std::vector<std::string> splitLines(const std::string & text);

/// Parse a whole string as a double / integer / bool ("true" / "false"); empty on error.
std::optional<double> parseDouble(const std::string & text);
std::optional<int64_t> parseInteger(const std::string & text);
std::optional<bool> parseBool(const std::string & text);

}  // namespace dharma_rviz
