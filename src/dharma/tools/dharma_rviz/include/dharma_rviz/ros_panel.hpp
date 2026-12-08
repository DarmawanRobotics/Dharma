#pragma once

#include <memory>
#include <string>

#include <QGroupBox>
#include <QLabel>
#include <QLayout>
#include <QTimer>

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/common/tones.hpp"
#include "dharma_rviz/service_caller.hpp"

namespace dharma_rviz
{

/// Base panel: its own rclcpp node (unique name per instance) spun from the Qt event loop,
/// a ServiceCaller with timeouts, a one-second tick for staleness and shared styling.
class RosPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  /// node_base names the node ("dharma_rviz_<node_base>_<pid>_<n>").
  RosPanel(const std::string & node_base, int max_width, QWidget * parent = nullptr);
  ~RosPanel() override;

  /// Create the node, call setupRos() and start pumping callbacks.
  void onInitialize() override;

  /// Show text on a label in a tone.
  static void setStatus(QLabel * label, const std::string & text, Tone tone);

  /// Grey out a label whose value stopped arriving, with its age.
  static void showStale(QLabel * label, const std::string & last_text, double age_sec);

  /// showStale() when a value was seen and stopped arriving; true when it did.
  static bool showIfStale(
    QLabel * label, const std::string & last_text, const Staleness & staleness, double now_sec);

  /// A label that wraps its text.
  static QLabel * wrappedLabel(const QString & text = QString());

  /// Wrap a layout in a compact titled group box.
  static QGroupBox * makeGroup(const QString & title, QLayout * layout);

  /// Steady-clock seconds (for staleness).
  static double nowSec();

protected:
  /// Create publishers, subscriptions and clients on node_.
  virtual void setupRos() = 0;

  /// Called once a second on the Qt thread (grey out stale values).
  virtual void onTick() {}

  rclcpp::Node::SharedPtr node_;
  ServiceCaller caller_;

private Q_SLOTS:
  /// Process pending ROS callbacks on the Qt thread.
  void onSpinRos();

private:
  std::string node_base_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  QTimer * spin_timer_{nullptr};
  QTimer * tick_timer_{nullptr};
};

}  // namespace dharma_rviz
