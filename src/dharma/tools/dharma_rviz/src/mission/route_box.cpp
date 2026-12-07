#include "dharma_rviz/mission/route_box.hpp"

#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

namespace
{
/// Default sites directory of the stack (path_loader_node sites_dir).
const char * const kSitesDir = "dharma/map";
}  // namespace

RouteBox::RouteBox(QWidget * parent) : QGroupBox("Route", parent)
{
  start_button_ = new QPushButton("Start Recording");
  stop_button_ = new QPushButton("Stop Recording");
  dwell_spin_ = new QDoubleSpinBox;
  dwell_spin_->setRange(0.0, 600.0);
  dwell_spin_->setDecimals(1);
  dwell_spin_->setValue(10.0);
  dwell_spin_->setSuffix(" s");
  dwell_spin_->setToolTip("Dwell time at the stop point");
  mark_button_ = new QPushButton("Mark Stop Point");
  record_label_ = new QLabel("not recording");
  record_label_->setWordWrap(true);

  file_edit_ = new QLineEdit;
  file_edit_->setPlaceholderText("<site>/routes/<route>.csv (inside the sites dir)");
  browse_button_ = new QPushButton("...");
  browse_button_->setToolTip("Pick a route file (when RViz runs on the robot)");
  load_button_ = new QPushButton("Load Route");
  load_label_ = new QLabel("no route loaded");
  load_label_->setWordWrap(true);

  auto * record_row = new QHBoxLayout;
  record_row->addWidget(start_button_);
  record_row->addWidget(stop_button_);
  auto * mark_row = new QHBoxLayout;
  mark_row->addWidget(new QLabel("Dwell:"));
  mark_row->addWidget(dwell_spin_);
  mark_row->addWidget(mark_button_);
  auto * file_row = new QHBoxLayout;
  file_row->addWidget(file_edit_, 1);
  file_row->addWidget(browse_button_);

  auto * layout = new QVBoxLayout;
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(2);
  layout->addLayout(record_row);
  layout->addLayout(mark_row);
  layout->addWidget(record_label_);
  layout->addLayout(file_row);
  layout->addWidget(load_button_);
  layout->addWidget(load_label_);
  setLayout(layout);

  connect(start_button_, &QPushButton::clicked, this, &RouteBox::onStartRecording);
  connect(stop_button_, &QPushButton::clicked, this, &RouteBox::onStopRecording);
  connect(mark_button_, &QPushButton::clicked, this, &RouteBox::onMarkStopPoint);
  connect(browse_button_, &QPushButton::clicked, this, &RouteBox::onBrowse);
  connect(load_button_, &QPushButton::clicked, this, &RouteBox::onLoad);
}

void RouteBox::connectRos(const rclcpp::Node::SharedPtr & node, const ServiceCaller * caller)
{
  caller_ = caller;
  start_client_ = node->create_client<std_srvs::srv::Trigger>("route/start");
  stop_client_ = node->create_client<std_srvs::srv::Trigger>("route/stop");
  mark_client_ =
    node->create_client<dharma_interfaces::srv::MarkStopPoint>("route/mark_stop_point");
  load_client_ = node->create_client<dharma_interfaces::srv::LoadPath>("navigation/load_path");
  saved_sub_ = node->create_subscription<std_msgs::msg::String>(
    "route/saved", rclcpp::QoS(20), [this](const std_msgs::msg::String::SharedPtr msg) {
      RosPanel::setStatus(record_label_, "saved " + msg->data, Tone::Info);
      file_edit_->setText(QString::fromStdString(msg->data));
    });
}

void RouteBox::setBusy(bool busy)
{
  start_button_->setEnabled(!busy);
  stop_button_->setEnabled(!busy);
  mark_button_->setEnabled(!busy);
}

void RouteBox::callRecorder(
  const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client, bool start)
{
  if (!caller_) {
    return;
  }
  setBusy(true);
  RosPanel::setStatus(record_label_, start ? "starting..." : "stopping...", Tone::Pending);
  caller_->call(
    client, std::make_shared<std_srvs::srv::Trigger::Request>(),
    [this, start](bool ok, const std::string & message) {
      setBusy(false);
      const Tone tone = ok ? (start ? Tone::Busy : Tone::Good) : Tone::Bad;
      RosPanel::setStatus(record_label_, (ok && start ? "recording: " : "") + message, tone);
    });
}

void RouteBox::onStartRecording() { callRecorder(start_client_, true); }

void RouteBox::onStopRecording() { callRecorder(stop_client_, false); }

void RouteBox::onMarkStopPoint()
{
  if (!caller_) {
    return;
  }
  auto request = std::make_shared<dharma_interfaces::srv::MarkStopPoint::Request>();
  request->dwell_sec = static_cast<float>(dwell_spin_->value());
  setBusy(true);
  caller_->call(mark_client_, request, [this](bool ok, const std::string & message) {
    setBusy(false);
    RosPanel::setStatus(record_label_, message, ok ? Tone::Busy : Tone::Bad);
  });
}

void RouteBox::onBrowse()
{
  const QString current = file_edit_->text().trimmed();
  const QString start =
    current.isEmpty() ? QDir::homePath() + "/" + kSitesDir : QFileInfo(current).absolutePath();
  const QString file =
    QFileDialog::getOpenFileName(this, "Select route CSV", start, "CSV files (*.csv)");
  if (!file.isEmpty()) {
    file_edit_->setText(file);
  }
}

void RouteBox::onLoad()
{
  const std::string path = file_edit_->text().trimmed().toStdString();
  if (!caller_ || path.empty()) {
    RosPanel::setStatus(load_label_, "enter a route file", Tone::Warn);
    return;
  }
  auto request = std::make_shared<dharma_interfaces::srv::LoadPath::Request>();
  request->path = path;
  load_button_->setEnabled(false);
  RosPanel::setStatus(load_label_, "loading...", Tone::Pending);
  caller_->call(load_client_, request, [this](bool ok, const std::string & message) {
    load_button_->setEnabled(true);
    RosPanel::setStatus(load_label_, message, replyTone(ok));
  });
}

}  // namespace dharma_rviz
