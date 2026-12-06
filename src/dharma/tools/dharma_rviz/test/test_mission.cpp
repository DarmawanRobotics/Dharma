#include <memory>
#include <string>

#include <QDoubleSpinBox>
#include <QLabel>
#include <QObject>

#include <dharma_interfaces/msg/control_status.hpp>
#include <dharma_interfaces/msg/planner_status.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include "dharma_rviz/control_panel.hpp"
#include "dharma_rviz/mission/goal_box.hpp"
#include "dharma_rviz/service_caller.hpp"
#include "panel_fixture.hpp"

using dharma_interfaces::msg::ControlStatus;
using dharma_interfaces::msg::PlannerStatus;
using geometry_msgs::msg::PoseStamped;

namespace dharma_rviz
{

namespace
{
PoseStamped goal(const std::string & frame, double x)
{
  PoseStamped msg;
  msg.header.frame_id = frame;
  msg.pose.position.x = x;
  msg.pose.position.y = 1.0;
  msg.pose.orientation.w = 1.0;
  return msg;
}

/// The visible (not hidden) label of the widget that contains text, or nullptr.
QLabel * shownLabel(QWidget * widget, const QString & text)
{
  for (auto * label : widget->findChildren<QLabel *>()) {
    if (!label->isHidden() && label->text().contains(text)) {
      return label;
    }
  }
  return nullptr;
}

/// True when a label of the widget contains text.
bool hasLabelWith(QWidget * widget, const QString & text)
{
  for (auto * label : widget->findChildren<QLabel *>()) {
    if (label->text().contains(text)) {
      return true;
    }
  }
  return false;
}
}  // namespace

class GoalBoxTest : public PanelTest
{
protected:
  void SetUp() override
  {
    PanelTest::SetUp();
    // A namespaced node: the goal topic must follow it (relative name, remappable).
    node_ = std::make_shared<rclcpp::Node>("test_goal_box", "/goal_ns");
    executor_->add_node(node_);
    box_ = std::make_unique<GoalBox>();
    box_->connectRos(node_, &caller_);
    publisher_ = server_->create_publisher<PoseStamped>("/goal_ns/goal_pose", rclcpp::QoS(5));
    status_pub_ = server_->create_publisher<PlannerStatus>(
      "/goal_ns/planner/status", rclcpp::QoS(1).transient_local());
  }

  void TearDown() override
  {
    box_.reset();
    executor_->remove_node(node_);
    node_.reset();
    PanelTest::TearDown();
  }

  QDoubleSpinBox * xSpin() { return box_->findChildren<QDoubleSpinBox *>().at(0); }

  QObject context_;
  ServiceCaller caller_{&context_};
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<GoalBox> box_;
  rclcpp::Publisher<PoseStamped>::SharedPtr publisher_;
  rclcpp::Publisher<PlannerStatus>::SharedPtr status_pub_;
};

// The goal topic is relative: a namespaced panel node listens on <ns>/goal_pose.
TEST_F(GoalBoxTest, GoalTopicIsRelative)
{
  EXPECT_TRUE(waitFor([this]() { return publisher_->get_subscription_count() > 0; }));
}

// planner/go_to takes map poses: a goal in another frame is refused, the pose stays unchanged.
TEST_F(GoalBoxTest, GoalInAnotherFrameIsRefused)
{
  ASSERT_TRUE(waitFor([this]() { return publisher_->get_subscription_count() > 0; }));
  publisher_->publish(goal("odom", 5.0));
  EXPECT_TRUE(waitFor([this]() { return hasLabelWith(box_.get(), "'odom' refused"); }));
  EXPECT_DOUBLE_EQ(xSpin()->value(), 0.0);

  publisher_->publish(goal("map", 2.0));
  EXPECT_TRUE(waitFor([this]() { return xSpin()->value() == 2.0; }));
  publisher_->publish(goal("", 3.0));  // an empty frame counts as map
  EXPECT_TRUE(waitFor([this]() { return xSpin()->value() == 3.0; }));
}

// Until control/status arrives, and when it stops, the Mission panel says the e-stop is unknown.
TEST_F(PanelTest, MissionMarksControlStatusUnknownAndStale)
{
  auto panel = std::make_unique<ControlPanel>();
  panel->onInitialize();
  EXPECT_TRUE(waitFor([&panel]() { return shownLabel(panel.get(), "control status unknown"); }));

  auto publisher =
    server_->create_publisher<ControlStatus>("control/status", rclcpp::QoS(1).transient_local());
  ControlStatus msg;
  msg.estop = false;
  publisher->publish(msg);
  EXPECT_TRUE(waitFor([&panel]() { return !shownLabel(panel.get(), "control status"); }));
  // No further status: after the stale timeout (3 s) the banner comes back.
  EXPECT_TRUE(waitFor([&panel]() { return shownLabel(panel.get(), "control status stale"); }, 6.0));
}

// The map frame comes from the robot profile: the box takes it from the planner/status header.
TEST_F(GoalBoxTest, GoalFrameFollowsThePlannerMapFrame)
{
  ASSERT_TRUE(waitFor([this]() { return publisher_->get_subscription_count() > 0; }));
  ASSERT_TRUE(waitFor([this]() { return status_pub_->get_subscription_count() > 0; }));
  PlannerStatus status;
  status.header.frame_id = "world";
  status.message = "world planner";
  status_pub_->publish(status);
  ASSERT_TRUE(waitFor([this]() { return hasLabelWith(box_.get(), "world planner"); }));

  publisher_->publish(goal("world", 4.0));
  EXPECT_TRUE(waitFor([this]() { return xSpin()->value() == 4.0; }));
  publisher_->publish(goal("/world", 6.0));  // a leading slash names the same frame
  EXPECT_TRUE(waitFor([this]() { return xSpin()->value() == 6.0; }));
  publisher_->publish(goal("map", 5.0));
  EXPECT_TRUE(waitFor([this]() { return hasLabelWith(box_.get(), "'map' refused"); }));
  EXPECT_TRUE(hasLabelWith(box_.get(), "'world'"));
  EXPECT_DOUBLE_EQ(xSpin()->value(), 6.0);
}

}  // namespace dharma_rviz
