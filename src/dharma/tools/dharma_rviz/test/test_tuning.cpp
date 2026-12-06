#include <memory>
#include <string>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QPlainTextEdit>
#include <QSpinBox>
#include <QWheelEvent>

#include "dharma_rviz/tuning/param_yaml.hpp"
#include "dharma_rviz/tuning_panel.hpp"
#include "panel_fixture.hpp"

namespace dharma_rviz
{

namespace
{
/// A node with a small set of parameters like the stack's config dataclasses declare them.
rclcpp::Node::SharedPtr makeTarget(const std::string & name, const std::string & prefix)
{
  auto node = std::make_shared<rclcpp::Node>(name);
  rcl_interfaces::msg::ParameterDescriptor gain;
  gain.description = "a small gain [1/s]";
  rcl_interfaces::msg::FloatingPointRange range;
  range.from_value = 0.0;
  range.to_value = 0.01;
  gain.floating_point_range.push_back(range);
  node->declare_parameter(prefix + "gain", 0.00012345, gain);
  rcl_interfaces::msg::ParameterDescriptor frozen;
  frozen.read_only = true;
  node->declare_parameter(prefix + "rate", 20.0, frozen);
  node->declare_parameter(prefix + "frames", std::vector<std::string>{"a, b", "c"});
  rcl_interfaces::msg::ParameterDescriptor mode;
  mode.description = "how to pass (path_shift | heading)";
  node->declare_parameter(prefix + "mode", std::string("heading"), mode);
  return node;
}

/// True when the panel shows a parameter group with this title.
bool hasGroup(QWidget * panel, const QString & title)
{
  for (auto * group : panel->findChildren<QGroupBox *>()) {
    if (group->title() == title) {
      return true;
    }
  }
  return false;
}

/// Ask the panel to load target (the first combo box is the node selector).
void load(TuningPanel * panel, const std::string & target)
{
  panel->findChild<QComboBox *>("node")->setCurrentText(QString::fromStdString(target));
  PanelTest::button(panel, "Load")->click();
}
}  // namespace

class TuningTest : public PanelTest
{
protected:
  void start(const std::string & target_name, const std::string & prefix = "")
  {
    target_ = makeTarget(target_name, prefix);
    executor_->add_node(target_);
    panel_ = std::make_unique<TuningPanel>();
    panel_->onInitialize();
    load(panel_.get(), "/" + target_name);
  }

  void TearDown() override
  {
    panel_.reset();
    if (target_) {
      executor_->remove_node(target_);
    }
    PanelTest::TearDown();
  }

  QDoubleSpinBox * gainSpin()
  {
    QDoubleSpinBox * found = nullptr;
    for (auto * spin : panel_->findChildren<QDoubleSpinBox *>()) {
      if (spin->isEnabled()) {
        found = spin;
      }
    }
    return found;
  }

  rclcpp::Node::SharedPtr target_;
  std::unique_ptr<TuningPanel> panel_;
};

// Finding #9: ranges come from the descriptors, apply-on-change is off, read-only is disabled.
TEST_F(TuningTest, EditorsFollowTheDescriptors)
{
  start("tuning_target_ranges");
  ASSERT_TRUE(waitFor([this]() { return gainSpin() != nullptr; }));
  QDoubleSpinBox * gain = gainSpin();
  EXPECT_DOUBLE_EQ(gain->minimum(), 0.0);
  EXPECT_DOUBLE_EQ(gain->maximum(), 0.01);
  EXPECT_DOUBLE_EQ(gain->value(), 0.00012345);  // enough decimals (#15)
  EXPECT_FALSE(button(panel_.get(), "Apply") == nullptr);
  for (auto * box : panel_->findChildren<QCheckBox *>()) {
    if (box->text() == "Apply on change") {
      EXPECT_FALSE(box->isChecked());
    }
  }
  int read_only = 0;
  for (auto * spin : panel_->findChildren<QDoubleSpinBox *>()) {
    read_only += spin->isEnabled() ? 0 : 1;
  }
  EXPECT_EQ(read_only, 1);  // "rate"
  // String arrays are edited one item per line; commas stay inside an item (#15).
  auto * list = panel_->findChild<QPlainTextEdit *>();
  ASSERT_NE(list, nullptr);
  EXPECT_EQ(list->toPlainText(), QString("a, b\nc"));
  // Choices from the description become a combo box.
  bool combo = false;
  for (auto * box : panel_->findChildren<QComboBox *>()) {
    combo = combo || box->findText("path_shift") >= 0;
  }
  EXPECT_TRUE(combo);
}

// Finding #9: the mouse wheel does not edit an unfocused spin box; edits wait for Apply.
TEST_F(TuningTest, WheelIgnoredAndEditsWaitForApply)
{
  start("tuning_target_apply");
  ASSERT_TRUE(waitFor([this]() { return gainSpin() != nullptr; }));
  QDoubleSpinBox * gain = gainSpin();
  EXPECT_EQ(gain->focusPolicy(), Qt::StrongFocus);
  const double before = gain->value();
  QWheelEvent wheel(
    QPointF(5, 5), QPointF(5, 5), QPoint(0, 0), QPoint(0, 120), Qt::NoButton, Qt::NoModifier,
    Qt::NoScrollPhase, false);
  QApplication::sendEvent(gain, &wheel);
  EXPECT_DOUBLE_EQ(gain->value(), before);

  gain->setValue(0.005);
  settle(0.5);
  EXPECT_DOUBLE_EQ(target_->get_parameter("gain").as_double(), 0.00012345);  // not applied yet
  button(panel_.get(), "Apply")->click();
  EXPECT_TRUE(waitFor([this]() { return target_->get_parameter("gain").as_double() == 0.005; }));
}

// Finding #15: a second Load replaces the form; a late answer of the first never mixes in.
TEST_F(TuningTest, SecondLoadWins)
{
  auto other = makeTarget("tuning_target_second", "other.");
  executor_->add_node(other);
  start("tuning_target_first");  // parameters without a prefix
  load(panel_.get(), "/tuning_target_second");
  ASSERT_TRUE(waitFor([this]() { return hasGroup(panel_.get(), "other"); }));
  settle(1.0);  // the first node's answers arrive meanwhile and must be dropped
  EXPECT_TRUE(hasGroup(panel_.get(), "other"));
  // Only the second node's two doubles (other.gain, other.rate), none of the first's.
  EXPECT_EQ(panel_->findChildren<QDoubleSpinBox *>().size(), 2) << "first target leaked in";
  executor_->remove_node(other);
}

// The node list comes from the graph: no hard-coded root-namespace names that miss a namespace.
TEST_F(TuningTest, NodeListComesFromTheGraph)
{
  panel_ = std::make_unique<TuningPanel>();
  auto * combo = panel_->findChild<QComboBox *>("node");
  EXPECT_LT(combo->findText("/planner_node"), 0);
  panel_->onInitialize();
  const QString server = QString::fromStdString(server_->get_fully_qualified_name());
  EXPECT_TRUE(waitFor([combo, server]() { return combo->findText(server) >= 0; }));
}

// Save YAML keys the file by the full node name, so it matches the node under a namespace.
TEST_F(TuningTest, SavedYamlKeysTheFullNodeName)
{
  target_ = std::make_shared<rclcpp::Node>("tuning_target_yaml", "/tuning_ns");
  target_->declare_parameter("gain", 0.5);
  executor_->add_node(target_);
  panel_ = std::make_unique<TuningPanel>();
  panel_->onInitialize();
  load(panel_.get(), "/tuning_ns/tuning_target_yaml");
  std::string error;
  ASSERT_TRUE(waitFor([this, &error]() { return panel_->parametersFile(error).has_value(); }));
  const std::string yaml = *panel_->parametersFile(error);
  EXPECT_EQ(yaml.rfind("/tuning_ns/tuning_target_yaml:\n  ros__parameters:\n", 0), 0u) << yaml;
  EXPECT_NE(yaml.find("    gain: 0.5\n"), std::string::npos) << yaml;
}

// Finding #15: the YAML export keeps every digit and the types.
TEST(TuningYaml, ExportKeepsPrecision)
{
  const std::string yaml = parametersYaml(
    "node", {rclcpp::Parameter("gain", 0.00012345), rclcpp::Parameter("n", 3),
             rclcpp::Parameter("frames", std::vector<std::string>{"a, b", "c"}),
             rclcpp::Parameter("on", true), rclcpp::Parameter("v", std::vector<double>{1.0, 0.1})});
  EXPECT_NE(yaml.find("node:\n  ros__parameters:\n"), std::string::npos);
  EXPECT_NE(yaml.find("    gain: 0.00012345\n"), std::string::npos) << yaml;
  EXPECT_NE(yaml.find("    n: 3\n"), std::string::npos);
  EXPECT_NE(yaml.find("    frames: [\"a, b\", \"c\"]\n"), std::string::npos);
  EXPECT_NE(yaml.find("    on: true\n"), std::string::npos);
  EXPECT_NE(yaml.find("    v: [1.0, 0.1]\n"), std::string::npos);
}

}  // namespace dharma_rviz
