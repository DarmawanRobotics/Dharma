#include "dharma_rviz/mission/navigation_box.hpp"

#include <QGridLayout>
#include <QVBoxLayout>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/tones.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

NavigationBox::NavigationBox(QWidget * parent) : QGroupBox("Navigation", parent)
{
  start_button_ = new QPushButton("Start");
  stop_button_ = new QPushButton("Stop");
  pause_button_ = new QPushButton("Pause");
  resume_button_ = new QPushButton("Resume");
  state_label_ = new QLabel("no navigation status");
  state_label_->setWordWrap(true);
  message_label_ = new QLabel;
  message_label_->setWordWrap(true);
  reply_label_ = new QLabel;
  reply_label_->setWordWrap(true);

  auto * buttons = new QGridLayout;
  buttons->addWidget(start_button_, 0, 0);
  buttons->addWidget(stop_button_, 0, 1);
  buttons->addWidget(pause_button_, 1, 0);
  buttons->addWidget(resume_button_, 1, 1);
  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(2);
  layout->addLayout(buttons);
  layout->addWidget(state_label_);
  layout->addWidget(message_label_);
  layout->addWidget(reply_label_);
  setLayout(layout);

  connect(start_button_, &QPushButton::clicked, this, [this]() { call(start_client_, "start"); });
  connect(stop_button_, &QPushButton::clicked, this, [this]() { call(stop_client_, "stop"); });
  connect(pause_button_, &QPushButton::clicked, this, [this]() { call(pause_client_, "pause"); });
  connect(
    resume_button_, &QPushButton::clicked, this, [this]() { call(resume_client_, "resume"); });
  updateButtons();
}

void NavigationBox::connectRos(const rclcpp::Node::SharedPtr & node, const ServiceCaller * caller)
{
  caller_ = caller;
  start_client_ = node->create_client<Trigger>("navigation/start");
  stop_client_ = node->create_client<Trigger>("navigation/stop");
  pause_client_ = node->create_client<Trigger>("navigation/pause");
  resume_client_ = node->create_client<Trigger>("navigation/resume");
  status_sub_ = node->create_subscription<dharma_interfaces::msg::NavigationStatus>(
    "navigation/status", rclcpp::QoS(1).transient_local(),
    [this](const dharma_interfaces::msg::NavigationStatus::SharedPtr msg) { onStatus(*msg); });
}

void NavigationBox::setEstop(bool estop)
{
  estop_ = estop;
  updateButtons();
}

void NavigationBox::onStatus(const dharma_interfaces::msg::NavigationStatus & msg)
{
  staleness_.touch(RosPanel::nowSec());
  known_ = true;
  state_ = msg.state;
  summary_ = navigationSummary(msg.state, msg.index, msg.count, msg.remaining, msg.pause_reasons);
  RosPanel::setStatus(state_label_, summary_, navigationTone(msg.state));
  message_label_->setText(QString::fromStdString(msg.message));
  updateButtons();
}

void NavigationBox::tick(double now_sec)
{
  if (staleness_.seen() && staleness_.stale(now_sec)) {
    RosPanel::showStale(state_label_, summary_, *staleness_.age(now_sec));
  }
}

void NavigationBox::updateButtons()
{
  const auto buttons = navigationButtons(known_, state_, estop_);
  start_button_->setEnabled(buttons.start);
  stop_button_->setEnabled(buttons.stop);
  pause_button_->setEnabled(buttons.pause);
  resume_button_->setEnabled(buttons.resume);
  const QString why = estop_ ? "disabled during the e-stop (release it in the Safety panel)" : "";
  start_button_->setToolTip(why);
  resume_button_->setToolTip(why);
}

void NavigationBox::call(
  const rclcpp::Client<Trigger>::SharedPtr & client, const std::string & action)
{
  if (!caller_) {
    return;
  }
  RosPanel::setStatus(reply_label_, action + "...", Tone::Pending);
  caller_->call(
    client, std::make_shared<Trigger::Request>(),
    [this, action](bool ok, const std::string & message) {
      RosPanel::setStatus(reply_label_, action + ": " + message, replyTone(ok));
    });
}

}  // namespace dharma_rviz
