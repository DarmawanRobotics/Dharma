#include "dharma_rviz/mission/goal_box.hpp"

#include <chrono>

#include <QHBoxLayout>
#include <QVBoxLayout>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/names.hpp"
#include "dharma_rviz/common/tones.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

namespace
{
/// planner/go_to plans before it answers.
constexpr std::chrono::milliseconds kGoToTimeout{20000};
constexpr double kDegToRad = 0.017453292519943295;

/// A tf frame name without its leading '/': "/map" and "map" name the same frame.
std::string bareFrame(const std::string & frame)
{
  return !frame.empty() && frame.front() == '/' ? frame.substr(1) : frame;
}

QDoubleSpinBox * makeSpin(double limit, int decimals, const QString & suffix)
{
  auto * spin = new QDoubleSpinBox;
  spin->setRange(-limit, limit);
  spin->setDecimals(decimals);
  spin->setSuffix(suffix);
  spin->setKeyboardTracking(false);
  return spin;
}
}  // namespace

GoalBox::GoalBox(QWidget * parent) : QGroupBox("Go To", parent)
{
  x_spin_ = makeSpin(100000.0, 2, " m");
  y_spin_ = makeSpin(100000.0, 2, " m");
  yaw_spin_ = makeSpin(180.0, 1, " °");
  go_button_ = new QPushButton("Go");
  cancel_button_ = new QPushButton("Cancel");
  status_label_ = new QLabel("no planner status");
  status_label_->setWordWrap(true);
  reply_label_ = new QLabel("2D Goal Pose fills in the pose, Go sends it");
  reply_label_->setWordWrap(true);

  auto * pose_row = new QHBoxLayout;
  pose_row->addWidget(x_spin_);
  pose_row->addWidget(y_spin_);
  pose_row->addWidget(yaw_spin_);
  auto * button_row = new QHBoxLayout;
  button_row->addWidget(go_button_);
  button_row->addWidget(cancel_button_);
  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(2);
  layout->addLayout(pose_row);
  layout->addLayout(button_row);
  layout->addWidget(status_label_);
  layout->addWidget(reply_label_);
  setLayout(layout);

  connect(go_button_, &QPushButton::clicked, this, &GoalBox::onGo);
  connect(cancel_button_, &QPushButton::clicked, this, &GoalBox::onCancel);
}

void GoalBox::connectRos(const rclcpp::Node::SharedPtr & node, const ServiceCaller * caller)
{
  caller_ = caller;
  go_client_ = node->create_client<dharma_interfaces::srv::GoTo>("planner/go_to");
  cancel_client_ = node->create_client<std_srvs::srv::Trigger>("planner/cancel");
  status_sub_ = node->create_subscription<dharma_interfaces::msg::PlannerStatus>(
    "planner/status", rclcpp::QoS(1).transient_local(),
    [this](const dharma_interfaces::msg::PlannerStatus::SharedPtr msg) { onStatus(*msg); });
  goal_sub_ = node->create_subscription<geometry_msgs::msg::PoseStamped>(
    "goal_pose", rclcpp::QoS(5),
    [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { onGoalPose(*msg); });
}

void GoalBox::setEstop(bool estop)
{
  estop_ = estop;
  go_button_->setEnabled(!estop_ && !pending_);
  go_button_->setToolTip(estop_ ? "disabled during the e-stop" : "");
}

void GoalBox::onStatus(const dharma_interfaces::msg::PlannerStatus & msg)
{
  staleness_.touch(RosPanel::nowSec());
  if (!msg.header.frame_id.empty()) {
    map_frame_ = bareFrame(msg.header.frame_id);
    map_frame_known_ = true;
  }
  summary_ = plannerStateName(msg.state);
  if (msg.path_length > 0.0f) {
    summary_ += "  " + formatValue(msg.remaining, 1, "m") + " of " +
                formatValue(msg.path_length, 1, "m") + " left";
  }
  if (!msg.message.empty()) {
    summary_ += "\n" + msg.message;
  }
  RosPanel::setStatus(status_label_, summary_, plannerTone(msg.state));
}

void GoalBox::onGoalPose(const geometry_msgs::msg::PoseStamped & msg)
{
  // planner/go_to reads x, y and yaw in its map frame, which comes from the robot profile and
  // arrives in the planner/status header: a pose in any other frame would send the robot to the
  // wrong place, so it is refused (an empty frame counts as the map frame).
  const std::string frame = bareFrame(msg.header.frame_id);
  if (!frame.empty() && frame != map_frame_) {
    const std::string assumed = map_frame_known_ ? "" : " (assumed: no planner/status yet)";
    RosPanel::setStatus(
      reply_label_,
      "goal in frame '" + frame + "' refused: Go To takes poses in the planner's map frame '" +
        map_frame_ + "'" + assumed + "; set the fixed frame to it",
      Tone::Bad);
    return;
  }
  const auto & q = msg.pose.orientation;
  x_spin_->setValue(msg.pose.position.x);
  y_spin_->setValue(msg.pose.position.y);
  yaw_spin_->setValue(yawOf(q.x, q.y, q.z, q.w) / kDegToRad);
  RosPanel::setStatus(
    reply_label_, "goal from 2D Goal Pose (" + map_frame_ + "): press Go", Tone::Neutral);
}

void GoalBox::tick(double now_sec)
{
  if (staleness_.seen() && staleness_.stale(now_sec)) {
    RosPanel::showStale(status_label_, summary_, *staleness_.age(now_sec));
  }
}

void GoalBox::onGo()
{
  if (!caller_ || estop_) {
    return;
  }
  auto request = std::make_shared<dharma_interfaces::srv::GoTo::Request>();
  request->x = x_spin_->value();
  request->y = y_spin_->value();
  request->yaw = yaw_spin_->value() * kDegToRad;
  pending_ = true;
  go_button_->setEnabled(false);
  RosPanel::setStatus(reply_label_, "planning...", Tone::Pending);
  caller_->call(
    go_client_, request,
    [this](bool ok, const std::string & message) {
      pending_ = false;
      go_button_->setEnabled(!estop_);
      RosPanel::setStatus(reply_label_, "go to: " + message, replyTone(ok));
    },
    kGoToTimeout);
}

void GoalBox::onCancel()
{
  if (!caller_) {
    return;
  }
  caller_->call(
    cancel_client_, std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](bool ok, const std::string & message) {
      RosPanel::setStatus(reply_label_, "cancel: " + message, replyTone(ok));
    });
}

}  // namespace dharma_rviz
