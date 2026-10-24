#include "dharma_rviz/status_panel.hpp"

#include <algorithm>
#include <cmath>

#include <QHBoxLayout>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/names.hpp"

namespace dharma_rviz
{

namespace
{
QLabel * wrapped(const QString & text)
{
  auto * label = new QLabel(text);
  label->setWordWrap(true);
  return label;
}
}  // namespace

StatusPanel::StatusPanel(QWidget * parent) : RosPanel("status", 280, parent)
{
  battery_bar_ = new QProgressBar;
  battery_bar_->setRange(0, 100);
  battery_bar_->setTextVisible(false);
  battery_bar_->setFixedSize(60, 12);
  battery_label_ = wrapped("battery: no data");
  motor_label_ = wrapped("motors: no data");
  diagnostics_label_ = wrapped("no diagnostics");
  health_label_ = wrapped("no health status");
  odometry_label_ = wrapped("no odometry status");
  cmd_vel_widget_ = new CmdVelWidget;
  cmd_vel_label_ = new QLabel("no cmd_vel");

  auto * battery_row = new QHBoxLayout;
  battery_row->addWidget(battery_bar_);
  battery_row->addWidget(battery_label_, 1);
  auto * robot_layout = new QVBoxLayout;
  robot_layout->addLayout(battery_row);
  robot_layout->addWidget(motor_label_);
  auto * diagnostics_layout = new QVBoxLayout;
  diagnostics_layout->addWidget(health_label_);
  diagnostics_layout->addWidget(odometry_label_);
  diagnostics_layout->addWidget(diagnostics_label_);
  auto * cmd_vel_layout = new QHBoxLayout;
  cmd_vel_layout->addWidget(cmd_vel_widget_);
  cmd_vel_layout->addWidget(cmd_vel_label_, 1);

  auto * main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(4, 4, 4, 4);
  main_layout->setSpacing(4);
  main_layout->addWidget(makeGroup("Robot", robot_layout));
  main_layout->addWidget(makeGroup("Health", diagnostics_layout));
  main_layout->addWidget(makeGroup("Cmd Vel", cmd_vel_layout));
  main_layout->addStretch();
  setLayout(main_layout);
}

void StatusPanel::setupRos()
{
  // Relative names: remap from the rviz2 command line, e.g. -r battery:=/robot/battery.
  // Best effort subscriptions match reliable and best effort publishers alike.
  const auto sensor = rclcpp::SensorDataQoS();
  battery_sub_ = node_->create_subscription<sensor_msgs::msg::BatteryState>(
    "battery", sensor,
    [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) { onBattery(*msg); });
  motor_sub_ = node_->create_subscription<std_msgs::msg::Float32MultiArray>(
    "motor_temperature", sensor,
    [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) { onMotorTemperature(*msg); });
  diagnostics_sub_ = node_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
    "diagnostics", rclcpp::QoS(50).best_effort(),
    [this](const diagnostic_msgs::msg::DiagnosticArray::SharedPtr msg) { onDiagnostics(*msg); });
  health_sub_ = node_->create_subscription<dharma_interfaces::msg::HealthStatus>(
    "health/status", rclcpp::QoS(1).transient_local(),
    [this](const dharma_interfaces::msg::HealthStatus::SharedPtr msg) { onHealth(*msg); });
  odometry_sub_ = node_->create_subscription<dharma_interfaces::msg::OdometryStatus>(
    "odometry/status", rclcpp::QoS(1).transient_local(),
    [this](const dharma_interfaces::msg::OdometryStatus::SharedPtr msg) { onOdometry(*msg); });
  cmd_vel_sub_ = node_->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", sensor, [this](const geometry_msgs::msg::Twist::SharedPtr msg) { onCmdVel(*msg); });
}

void StatusPanel::onBattery(const sensor_msgs::msg::BatteryState & msg)
{
  battery_staleness_.touch(nowSec());
  const bool known = std::isfinite(msg.percentage);
  const int percent = known ? static_cast<int>(std::round(msg.percentage * 100.0f)) : 0;
  battery_bar_->setValue(std::clamp(percent, 0, 100));
  battery_bar_->setStyleSheet(QString::fromStdString(
    "QProgressBar::chunk { background-color: " + toneColor(batteryTone(msg.percentage)) + "; }"));
  battery_text_ = (known ? std::to_string(percent) + " %" : std::string("unknown")) + "\n" +
                  formatValue(msg.voltage, 1, "V") + "  " + formatValue(msg.current, 1, "A") +
                  "  " + formatValue(msg.temperature, 0, "°C");
  setStatus(battery_label_, battery_text_, batteryTone(msg.percentage));
}

void StatusPanel::onMotorTemperature(const std_msgs::msg::Float32MultiArray & msg)
{
  if (msg.data.empty()) {
    return;
  }
  motor_staleness_.touch(nowSec());
  const auto hottest = std::max_element(msg.data.begin(), msg.data.end());
  const auto index = std::distance(msg.data.begin(), hottest);
  motor_text_ =
    "motors max " + formatValue(*hottest, 0, "°C") + " (#" + std::to_string(index) + ")";
  setStatus(motor_label_, motor_text_, temperatureTone(*hottest));
}

void StatusPanel::onDiagnostics(const diagnostic_msgs::msg::DiagnosticArray & msg)
{
  const double now = nowSec();
  for (const auto & status : msg.status) {
    std::string message = status.message;
    for (const auto & kv : status.values) {
      if (kv.key == "control_mode" || kv.key == "function_mode") {
        message += " | " + kv.value;
      }
    }
    diagnostics_.update(status.name, status.level, message, now);
  }
  diagnostics_seen_ = diagnostics_seen_ || !msg.status.empty();
  showDiagnostics(now);
}

void StatusPanel::showDiagnostics(double now_sec)
{
  if (!diagnostics_seen_) {
    return;
  }
  const auto worst = diagnostics_.worst(now_sec);
  if (!worst) {
    setStatus(diagnostics_label_, "diagnostics: none fresh", Tone::Stale);
    return;
  }
  const int problems = diagnostics_.problems(now_sec);
  const int fresh = diagnostics_.fresh(now_sec);
  std::string text = diagnosticLevelName(worst->level) + " " + worst->name + ": " + worst->message;
  text += "\n" + std::to_string(problems) + " of " + std::to_string(fresh) + " not OK";
  setStatus(diagnostics_label_, text, diagnosticTone(worst->level));
}

void StatusPanel::onHealth(const dharma_interfaces::msg::HealthStatus & msg)
{
  health_staleness_.touch(nowSec());
  health_text_ = "health " + healthLevelName(msg.level);
  if (msg.speed_scale < 1.0f) {
    health_text_ += ", speed limit " + formatValue(msg.speed_scale * 100.0, 0, "%");
  }
  for (const auto & issue : msg.issues) {
    health_text_ += "\n- " + issue;
  }
  setStatus(health_label_, health_text_, healthTone(msg.level));
}

void StatusPanel::onOdometry(const dharma_interfaces::msg::OdometryStatus & msg)
{
  odometry_staleness_.touch(nowSec());
  odometry_text_ = "odometry " + odometryStateName(msg.state) + "  " +
                   formatValue(msg.speed, 2, "m/s") +
                   (msg.message.empty() ? "" : "\n" + msg.message);
  setStatus(odometry_label_, odometry_text_, odometryTone(msg.state));
}

void StatusPanel::onCmdVel(const geometry_msgs::msg::Twist & msg)
{
  cmd_vel_staleness_.touch(nowSec());
  cmd_vel_widget_->setValues(msg.linear.x, msg.linear.y, msg.angular.z);
  cmd_vel_text_ = "vx " + formatValue(msg.linear.x, 2, "m/s") + "\nvy " +
                  formatValue(msg.linear.y, 2, "m/s") + "\nwz " +
                  formatValue(msg.angular.z, 2, "rad/s");
  setStatus(cmd_vel_label_, cmd_vel_text_, Tone::Neutral);
}

void StatusPanel::onTick()
{
  const double now = nowSec();
  auto grey = [now](const Staleness & staleness, QLabel * label, const std::string & text) {
    if (staleness.seen() && staleness.stale(now)) {
      showStale(label, text, *staleness.age(now));
    }
  };
  grey(battery_staleness_, battery_label_, battery_text_);
  grey(motor_staleness_, motor_label_, motor_text_);
  grey(health_staleness_, health_label_, health_text_);
  grey(odometry_staleness_, odometry_label_, odometry_text_);
  if (cmd_vel_staleness_.seen() && cmd_vel_staleness_.stale(now)) {
    cmd_vel_widget_->setValues(0.0, 0.0, 0.0);
    grey(cmd_vel_staleness_, cmd_vel_label_, cmd_vel_text_);
  }
  showDiagnostics(now);
}

}  // namespace dharma_rviz

PLUGINLIB_EXPORT_CLASS(dharma_rviz::StatusPanel, rviz_common::Panel)
