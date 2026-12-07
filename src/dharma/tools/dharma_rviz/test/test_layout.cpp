#include <gtest/gtest.h>

#include <algorithm>
#include <fstream>
#include <string>
#include <vector>

namespace
{

std::string trimmed(const std::string & text)
{
  const auto first = text.find_first_not_of(' ');
  return first == std::string::npos ? "" : text.substr(first);
}

/// The "Value:" of every "...Topic:" block of an RViz layout, in file order.
std::vector<std::string> layoutTopics(const std::string & file)
{
  std::ifstream in(file);
  std::vector<std::string> topics;
  bool in_topic = false;
  for (std::string line; std::getline(in, line);) {
    const auto text = trimmed(line);
    const bool topic_key = text.size() >= 6 && text.compare(text.size() - 6, 6, "Topic:") == 0;
    if (topic_key) {
      in_topic = true;
    } else if (in_topic && text.rfind("Value:", 0) == 0) {
      topics.push_back(trimmed(text.substr(6)));
      in_topic = false;
    }
  }
  return topics;
}

}  // namespace

// The layout follows RViz's namespace like the panels: a relative topic in a display or a tool
// resolves under the namespace RViz runs in ("map" is /map in the root namespace, /r1/map in r1).
TEST(Layout, EveryTopicIsRelative)
{
  const auto topics = layoutTopics(DHARMA_RVIZ_LAYOUT);
  ASSERT_GE(topics.size(), 10u) << DHARMA_RVIZ_LAYOUT;
  for (const auto & topic : topics) {
    EXPECT_FALSE(topic.empty());
    EXPECT_NE(topic.front(), '/') << topic;
  }
}

// RViz's 2D Goal Pose tool publishes where the Go To box listens, under any namespace.
TEST(Layout, GoalToolMeetsTheGoToBox)
{
  const auto topics = layoutTopics(DHARMA_RVIZ_LAYOUT);
  EXPECT_NE(std::find(topics.begin(), topics.end(), "goal_pose"), topics.end());
  EXPECT_NE(std::find(topics.begin(), topics.end(), "initialpose"), topics.end());
}
