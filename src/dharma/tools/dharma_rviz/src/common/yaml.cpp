#include "dharma_rviz/common/yaml.hpp"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace dharma_rviz
{

namespace
{
std::string trim(const std::string & text)
{
  const auto first = text.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return "";
  }
  const auto last = text.find_last_not_of(" \t\r\n");
  return text.substr(first, last - first + 1);
}
}  // namespace

std::string yamlDouble(double value)
{
  if (std::isnan(value)) {
    return ".nan";
  }
  if (std::isinf(value)) {
    return value > 0.0 ? ".inf" : "-.inf";
  }
  char buffer[64];
  for (int precision = 15; precision <= 17; ++precision) {
    std::snprintf(buffer, sizeof(buffer), "%.*g", precision, value);
    if (std::strtod(buffer, nullptr) == value) {
      break;
    }
  }
  // YAML 1.1 (PyYAML, launch) needs a '.' in the mantissa to read a float, also before 'e'.
  std::string text = buffer;
  if (text.find('.') == std::string::npos) {
    const auto exponent = text.find('e');
    text.insert(exponent == std::string::npos ? text.size() : exponent, ".0");
  }
  return text;
}

std::string yamlString(const std::string & value)
{
  std::string out = "\"";
  for (char c : value) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (c == '\n') {
      out += "\\n";
    } else {
      out += c;
    }
  }
  return out + "\"";
}

std::string yamlList(const std::vector<std::string> & items)
{
  std::string out = "[";
  for (size_t i = 0; i < items.size(); ++i) {
    out += (i == 0 ? "" : ", ") + items[i];
  }
  return out + "]";
}

std::vector<std::string> parseChoices(const std::string & description)
{
  const std::string text = trim(description);
  if (text.empty() || text.back() != ')') {
    return {};
  }
  const auto open = text.rfind('(');
  if (open == std::string::npos) {
    return {};
  }
  const std::string inner = text.substr(open + 1, text.size() - open - 2);
  if (inner.find('|') == std::string::npos) {
    return {};
  }
  std::vector<std::string> choices;
  size_t start = 0;
  while (start <= inner.size()) {
    const auto bar = inner.find('|', start);
    const auto end = bar == std::string::npos ? inner.size() : bar;
    const std::string choice = trim(inner.substr(start, end - start));
    if (choice.empty()) {
      return {};
    }
    choices.push_back(choice == "\"\"" ? std::string() : choice);  // "": the empty string
    start = end + 1;
  }
  return choices;
}

std::vector<std::string> splitLines(const std::string & text)
{
  std::vector<std::string> lines;
  size_t start = 0;
  while (start <= text.size()) {
    const auto newline = text.find('\n', start);
    const auto end = newline == std::string::npos ? text.size() : newline;
    const std::string line = trim(text.substr(start, end - start));
    if (!line.empty()) {
      lines.push_back(line);
    }
    start = end + 1;
  }
  return lines;
}

std::optional<double> parseDouble(const std::string & text)
{
  const std::string value = trim(text);
  if (value.empty()) {
    return std::nullopt;
  }
  char * end = nullptr;
  errno = 0;
  const double result = std::strtod(value.c_str(), &end);
  if (errno != 0 || *end != '\0') {
    return std::nullopt;
  }
  return result;
}

std::optional<int64_t> parseInteger(const std::string & text)
{
  const std::string value = trim(text);
  if (value.empty()) {
    return std::nullopt;
  }
  char * end = nullptr;
  errno = 0;
  const long long result = std::strtoll(value.c_str(), &end, 10);
  if (errno != 0 || *end != '\0') {
    return std::nullopt;
  }
  return static_cast<int64_t>(result);
}

std::optional<bool> parseBool(const std::string & text)
{
  const std::string value = trim(text);
  if (value == "true" || value == "True") {
    return true;
  }
  if (value == "false" || value == "False") {
    return false;
  }
  return std::nullopt;
}

}  // namespace dharma_rviz
