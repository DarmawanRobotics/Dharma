#include "dharma_rviz/safety_panel.hpp"

#include <chrono>

#include <QHBoxLayout>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/names.hpp"

namespace dharma_rviz
{

namespace
{
/// The e-stop must answer fast; a slow answer is reported as not confirmed.
constexpr std::chrono::milliseconds kEstopTimeout{2000};
}  // namespace

SafetyPanel::SafetyPanel(QWidget * parent) : RosPanel("safety", 280, parent)
{
  estop_button_ = new QPushButton("E-STOP");
  estop_button_->setMinimumHeight(52);
  estop_button_->setStyleSheet(
    "QPushButton { background-color: #d01010; color: white; font-size: 16pt; font-weight: 700;"
    "  border: 2px solid #800000; border-radius: 6px; }"
    "QPushButton:pressed { background-color: #900000; }");
  estop_button_->setToolTip("control/estop/engage: latch the e-stop (always available)");
  release_button_ = new QPushButton("Release");
  release_button_->setToolTip("control/estop/release: the source must send a neutral command");
  estop_label_ = new QLabel("no control status");
  estop_label_->setWordWrap(true);

  auto_button_ = new QPushButton("AUTO");
  auto_button_->setToolTip("control/set_mode auto: navigation drives");
  remote_button_ = new QPushButton("REMOTE");
  remote_button_->setToolTip("control/set_mode remote: the operator source drives");
  source_edit_ = new QLineEdit;
  source_edit_->setPlaceholderText("remote source (empty: first configured)");
  mode_label_ = new QLabel("--");
  mode_label_->setWordWrap(true);
  field_label_ = new QLabel("--");
  field_label_->setWordWrap(true);
  reply_label_ = new QLabel;
  reply_label_->setWordWrap(true);

  auto * estop_layout = new QVBoxLayout;
  estop_layout->addWidget(estop_button_);
  estop_layout->addWidget(release_button_);
  estop_layout->addWidget(estop_label_);
  auto * mode_row = new QHBoxLayout;
  mode_row->addWidget(auto_button_);
  mode_row->addWidget(remote_button_);
  auto * mode_layout = new QVBoxLayout;
  mode_layout->addLayout(mode_row);
  mode_layout->addWidget(source_edit_);
  mode_layout->addWidget(mode_label_);
  auto * field_layout = new QVBoxLayout;
  field_layout->addWidget(field_label_);

  auto * main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(4, 4, 4, 4);
  main_layout->setSpacing(4);
  main_layout->addWidget(makeGroup("E-Stop", estop_layout));
  main_layout->addWidget(makeGroup("Mode", mode_layout));
  main_layout->addWidget(makeGroup("Protective Field", field_layout));
  main_layout->addWidget(reply_label_);
  main_layout->addStretch();
  setLayout(main_layout);

  connect(estop_button_, &QPushButton::clicked, this, &SafetyPanel::onEngage);
  connect(release_button_, &QPushButton::clicked, this, &SafetyPanel::onRelease);
  connect(auto_button_, &QPushButton::clicked, this, [this]() { onSetMode("auto"); });
  connect(remote_button_, &QPushButton::clicked, this, [this]() { onSetMode("remote"); });
}

void SafetyPanel::setupRos()
{
  engage_client_ = node_->create_client<std_srvs::srv::Trigger>("control/estop/engage");
  release_client_ = node_->create_client<std_srvs::srv::Trigger>("control/estop/release");
  mode_client_ = node_->create_client<dharma_interfaces::srv::SetMode>("control/set_mode");
  estop_request_pub_ =
    node_->create_publisher<std_msgs::msg::String>("control/estop_request", rclcpp::QoS(20));
  status_sub_ = node_->create_subscription<dharma_interfaces::msg::ControlStatus>(
    "control/status", rclcpp::QoS(1).transient_local(),
    [this](const dharma_interfaces::msg::ControlStatus::SharedPtr msg) { onStatus(*msg); });
}

void SafetyPanel::onEngage()
{
  // Never disabled, never waits for a previous request: every press sends both requests.
  std_msgs::msg::String reason;
  reason.data = "rviz safety panel";
  estop_request_pub_->publish(reason);
  setStatus(reply_label_, "engaging the e-stop...", Tone::Pending);
  caller_.call(
    engage_client_, std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](bool ok, const std::string & message) {
      setStatus(
        reply_label_, ok ? "e-stop: " + message : "E-STOP NOT CONFIRMED: " + message,
        ok ? Tone::Warn : Tone::Bad);
    },
    kEstopTimeout);
}

void SafetyPanel::onRelease()
{
  setStatus(reply_label_, "releasing...", Tone::Pending);
  caller_.call(
    release_client_, std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](bool ok, const std::string & message) {
      setStatus(reply_label_, "release: " + message, replyTone(ok));
    });
}

void SafetyPanel::onSetMode(const std::string & mode)
{
  auto request = std::make_shared<dharma_interfaces::srv::SetMode::Request>();
  request->mode = mode;
  request->source = mode == "remote" ? source_edit_->text().trimmed().toStdString() : "";
  setStatus(reply_label_, "mode " + mode + "...", Tone::Pending);
  caller_.call(mode_client_, request, [this, mode](bool ok, const std::string & message) {
    setStatus(reply_label_, "mode " + mode + ": " + message, replyTone(ok));
  });
}

void SafetyPanel::onStatus(const dharma_interfaces::msg::ControlStatus & msg)
{
  using M = dharma_interfaces::msg::ControlStatus;
  staleness_.touch(nowSec());
  if (msg.estop) {
    estop_text_ = "ENGAGED";
    if (!msg.estop_reasons.empty()) {
      estop_text_ += ": " + join(msg.estop_reasons, ", ");
    }
  } else {
    estop_text_ = msg.armed ? "released, armed" : "released, waiting for a neutral command";
  }
  setStatus(estop_label_, estop_text_, msg.estop ? Tone::Bad : msg.armed ? Tone::Good : Tone::Busy);

  mode_text_ = controlModeName(msg.mode);
  if (msg.mode == M::MODE_REMOTE && !msg.remote_source.empty()) {
    mode_text_ += " (" + msg.remote_source + ")";
  }
  setStatus(mode_label_, mode_text_, msg.mode == M::MODE_AUTO ? Tone::Info : Tone::Busy);

  field_text_ = fieldStateName(msg.field) + "  clearance " + formatClearance(msg.clearance) +
                "\nspeed scale " + formatValue(msg.speed_scale * 100.0, 0, "%");
  setStatus(field_label_, field_text_, fieldTone(msg.field));
}

void SafetyPanel::onTick()
{
  const double now = nowSec();
  if (!staleness_.seen() || !staleness_.stale(now)) {
    return;
  }
  const double age = *staleness_.age(now);
  showStale(estop_label_, estop_text_, age);
  showStale(mode_label_, mode_text_, age);
  showStale(field_label_, field_text_, age);
}

}  // namespace dharma_rviz

PLUGINLIB_EXPORT_CLASS(dharma_rviz::SafetyPanel, rviz_common::Panel)
