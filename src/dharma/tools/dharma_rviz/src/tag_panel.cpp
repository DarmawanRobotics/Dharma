#include "dharma_rviz/tag_panel.hpp"

#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

#include "dharma_rviz/common/format.hpp"

namespace dharma_rviz
{

namespace
{
/// localization/record_tags averages for record_duration_sec (at most 60 s) plus a margin.
constexpr std::chrono::milliseconds kRecordTimeout{70000};
constexpr std::chrono::milliseconds kLocalizeTimeout{10000};
}  // namespace

TagPanel::TagPanel(QWidget * parent) : RosPanel("tags", 300, parent)
{
  record_button_ = new QPushButton("Record Tag Poses");
  record_button_->setToolTip(
    "Average the map pose of every visible tag for a few seconds and save it to the tag file. "
    "Do this while teaching, with the robot standing still.");
  localize_button_ = new QPushButton("Localize from Tag");
  localization_label_ = new QLabel("no localization status");
  localization_label_->setWordWrap(true);
  result_label_ = new QLabel("Stand still in view of a tag, then record.");
  result_label_->setWordWrap(true);
  result_label_->setTextInteractionFlags(Qt::TextSelectableByMouse);

  auto * layout = new QVBoxLayout;
  layout->addWidget(record_button_);
  layout->addWidget(localize_button_);
  layout->addWidget(localization_label_);
  layout->addWidget(result_label_);

  auto * main_layout = new QVBoxLayout;
  main_layout->setContentsMargins(4, 4, 4, 4);
  main_layout->addWidget(makeGroup("Tags", layout));
  main_layout->addStretch();
  setLayout(main_layout);

  connect(record_button_, &QPushButton::clicked, this, &TagPanel::onRecordTags);
  connect(localize_button_, &QPushButton::clicked, this, &TagPanel::onLocalize);
}

void TagPanel::setupRos()
{
  record_client_ = node_->create_client<std_srvs::srv::Trigger>("localization/record_tags");
  localize_client_ = node_->create_client<std_srvs::srv::Trigger>("localization/start");
  localization_sub_ = node_->create_subscription<dharma_interfaces::msg::LocalizationStatus>(
    "localization/status", rclcpp::QoS(1).transient_local(),
    [this](const dharma_interfaces::msg::LocalizationStatus::SharedPtr msg) {
      staleness_.touch(nowSec());
      localization_text_ =
        localizationSummary(msg->state, msg->source, msg->sigma_xy, msg->sigma_yaw);
      setStatus(localization_label_, localization_text_, localizationTone(msg->state));
    });
}

void TagPanel::onRecordTags()
{
  callTrigger(record_client_, "recording tags, keep the robot still...", kRecordTimeout);
}

void TagPanel::onLocalize() { callTrigger(localize_client_, "localizing...", kLocalizeTimeout); }

void TagPanel::setBusy(bool busy)
{
  record_button_->setEnabled(!busy);
  localize_button_->setEnabled(!busy);
}

void TagPanel::callTrigger(
  const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client, const std::string & busy_text,
  std::chrono::milliseconds timeout)
{
  setBusy(true);
  setStatus(result_label_, busy_text, Tone::Pending);
  caller_.call(
    client, std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this](bool ok, const std::string & message) {
      setBusy(false);
      setStatus(result_label_, message, replyTone(ok));
    },
    timeout);
}

void TagPanel::onTick()
{
  const double now = nowSec();
  if (staleness_.seen() && staleness_.stale(now)) {
    showStale(localization_label_, localization_text_, *staleness_.age(now));
  }
}

}  // namespace dharma_rviz

PLUGINLIB_EXPORT_CLASS(dharma_rviz::TagPanel, rviz_common::Panel)
