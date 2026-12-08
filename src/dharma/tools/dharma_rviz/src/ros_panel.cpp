#include "dharma_rviz/ros_panel.hpp"

#include <unistd.h>

#include <atomic>
#include <chrono>

#include "dharma_rviz/common/format.hpp"
#include "dharma_rviz/common/names.hpp"

namespace dharma_rviz
{

namespace
{
std::atomic<int> g_panel_count{0};
/// How often pending ROS callbacks run on the Qt thread.
constexpr std::chrono::milliseconds kSpinPeriod{50};
/// Period of onTick() (staleness is shown in whole seconds).
constexpr std::chrono::milliseconds kTickPeriod{1000};
}  // namespace

RosPanel::RosPanel(const std::string & node_base, int max_width, QWidget * parent)
: rviz_common::Panel(parent), caller_(this), node_base_(node_base)
{
  setMaximumWidth(max_width);
  setStyleSheet(
    "QWidget { font-size: 9pt; }"
    "QGroupBox { font-weight: 600; border: 1px solid #3a3a3a; border-radius: 4px;"
    "  margin-top: 7px; padding-top: 4px; }"
    "QGroupBox::title { subcontrol-origin: margin; left: 6px; padding: 0 3px; }"
    "QPushButton { padding: 2px 8px; min-height: 18px; }"
    "QLabel { padding: 0px; }"
    "QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox { padding: 1px 3px; min-height: 18px; }");
}

RosPanel::~RosPanel()
{
  if (executor_ && node_) {
    executor_->remove_node(node_);
  }
}

void RosPanel::onInitialize()
{
  // Two panels of the same type (or two RViz windows) must not share a node name.
  const auto name = uniqueNodeName("dharma_rviz_" + node_base_, getpid(), g_panel_count++);
  node_ = std::make_shared<rclcpp::Node>(
    name,
    rclcpp::NodeOptions().start_parameter_services(false).start_parameter_event_publisher(false));
  setupRos();
  // RViz runs Qt's event loop, not an rclcpp executor: pump callbacks from a timer so every
  // callback runs on the Qt thread.
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  spin_timer_ = new QTimer(this);
  connect(spin_timer_, &QTimer::timeout, this, &RosPanel::onSpinRos);
  spin_timer_->start(kSpinPeriod);
  tick_timer_ = new QTimer(this);
  connect(tick_timer_, &QTimer::timeout, this, [this]() { onTick(); });
  tick_timer_->start(kTickPeriod);
}

void RosPanel::onSpinRos() { executor_->spin_some(std::chrono::milliseconds(0)); }

void RosPanel::setStatus(QLabel * label, const std::string & text, Tone tone)
{
  label->setText(QString::fromStdString(text));
  label->setStyleSheet(QString::fromStdString(toneStyle(tone)));
}

void RosPanel::showStale(QLabel * label, const std::string & last_text, double age_sec)
{
  setStatus(label, last_text + "\n(stale: last " + formatAge(age_sec) + ")", Tone::Stale);
}

bool RosPanel::showIfStale(
  QLabel * label, const std::string & last_text, const Staleness & staleness, double now_sec)
{
  if (!staleness.seen() || !staleness.stale(now_sec)) {
    return false;
  }
  showStale(label, last_text, *staleness.age(now_sec));
  return true;
}

QLabel * RosPanel::wrappedLabel(const QString & text)
{
  auto * label = new QLabel(text);
  label->setWordWrap(true);
  return label;
}

QGroupBox * RosPanel::makeGroup(const QString & title, QLayout * layout)
{
  layout->setContentsMargins(4, 4, 4, 4);
  layout->setSpacing(2);
  auto * group = new QGroupBox(title);
  group->setLayout(layout);
  return group;
}

double RosPanel::nowSec()
{
  using std::chrono::duration;
  return duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace dharma_rviz
