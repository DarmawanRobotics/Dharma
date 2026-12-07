#include "dharma_rviz/control_panel.hpp"

#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/names.hpp"

namespace dharma_rviz
{

namespace
{
const char kControlUnknown[] = "control status unknown: the e-stop state is not known";
}  // namespace

ControlPanel::ControlPanel(QWidget * parent) : RosPanel("mission", 280, parent)
{
  estop_label_ = new QLabel;
  estop_label_->setWordWrap(true);
  setStatus(estop_label_, kControlUnknown, Tone::Stale);  // until control/status arrives

  localize_button_ = new QPushButton("Localize from Tag");
  localize_button_->setToolTip("localization/start: localize from a tag in view");
  localization_label_ = new QLabel("no localization status");
  localization_label_->setWordWrap(true);
  localize_reply_label_ = new QLabel;
  localize_reply_label_->setWordWrap(true);
  auto * localization_layout = new QVBoxLayout;
  localization_layout->addWidget(localize_button_);
  localization_layout->addWidget(localization_label_);
  localization_layout->addWidget(localize_reply_label_);

  route_box_ = new RouteBox;
  navigation_box_ = new NavigationBox;
  goal_box_ = new GoalBox;

  auto * main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(4, 4, 4, 4);
  main_layout->setSpacing(4);
  main_layout->addWidget(estop_label_);
  main_layout->addWidget(makeGroup("Localization", localization_layout));
  main_layout->addWidget(route_box_);
  main_layout->addWidget(navigation_box_);
  main_layout->addWidget(goal_box_);
  main_layout->addStretch();
  setLayout(main_layout);

  connect(localize_button_, &QPushButton::clicked, this, &ControlPanel::onLocalize);
}

void ControlPanel::setupRos()
{
  localize_client_ = node_->create_client<std_srvs::srv::Trigger>("localization/start");
  const auto latched = rclcpp::QoS(1).transient_local();
  localization_sub_ = node_->create_subscription<dharma_interfaces::msg::LocalizationStatus>(
    "localization/status", latched,
    [this](const dharma_interfaces::msg::LocalizationStatus::SharedPtr msg) {
      onLocalizationStatus(*msg);
    });
  control_sub_ = node_->create_subscription<dharma_interfaces::msg::ControlStatus>(
    "control/status", latched,
    [this](const dharma_interfaces::msg::ControlStatus::SharedPtr msg) { onControlStatus(*msg); });
  route_box_->connectRos(node_, &caller_);
  navigation_box_->connectRos(node_, &caller_);
  goal_box_->connectRos(node_, &caller_);
}

void ControlPanel::onLocalize()
{
  localize_button_->setEnabled(false);
  setStatus(localize_reply_label_, "localizing...", Tone::Pending);
  caller_.call(
    localize_client_, std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](bool ok, const std::string & message) {
      localize_button_->setEnabled(true);
      setStatus(localize_reply_label_, message, replyTone(ok));
    });
}

void ControlPanel::onLocalizationStatus(const dharma_interfaces::msg::LocalizationStatus & msg)
{
  localization_staleness_.touch(nowSec());
  localization_summary_ = localizationSummary(msg.state, msg.source, msg.sigma_xy, msg.sigma_yaw) +
                          (msg.message.empty() ? "" : "\n" + msg.message);
  setStatus(localization_label_, localization_summary_, localizationTone(msg.state));
}

void ControlPanel::onControlStatus(const dharma_interfaces::msg::ControlStatus & msg)
{
  // The last reported e-stop holds while control/status is stale: never enable Start blindly.
  control_staleness_.touch(nowSec());
  estop_ = msg.estop;
  navigation_box_->setEstop(msg.estop);
  goal_box_->setEstop(msg.estop);
  estop_label_->setVisible(msg.estop);
  if (msg.estop) {
    estop_text_ = "E-STOP: " + join(msg.estop_reasons, ", ");
    setStatus(estop_label_, estop_text_, Tone::Bad);
  }
}

void ControlPanel::onTick()
{
  const double now = nowSec();
  // Without a fresh control/status the e-stop state is unknown: say so instead of looking clear.
  if (!control_staleness_.seen()) {
    setStatus(estop_label_, kControlUnknown, Tone::Stale);
    estop_label_->setVisible(true);
  } else if (control_staleness_.stale(now)) {
    const std::string age = formatAge(*control_staleness_.age(now));
    setStatus(
      estop_label_,
      estop_ ? estop_text_ + "\n(control status stale: last " + age + ")"
             : "control status stale: last " + age + ", the e-stop state is not known",
      Tone::Stale);
    estop_label_->setVisible(true);
  }
  if (localization_staleness_.seen() && localization_staleness_.stale(now)) {
    showStale(localization_label_, localization_summary_, *localization_staleness_.age(now));
  }
  navigation_box_->tick(now);
  goal_box_->tick(now);
}

}  // namespace dharma_rviz

PLUGINLIB_EXPORT_CLASS(dharma_rviz::ControlPanel, rviz_common::Panel)
