#pragma once

#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>

#include <dharma_interfaces/srv/load_path.hpp>
#include <dharma_interfaces/srv/mark_stop_point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/service_caller.hpp"

namespace dharma_rviz
{

/// Route recording (route/start, route/stop, route/mark_stop_point) and loading
/// (navigation/load_path); route/saved fills in the file to load.
class RouteBox : public QGroupBox
{
  Q_OBJECT

public:
  explicit RouteBox(QWidget * parent = nullptr);

  /// Create clients and subscriptions on node; calls go through caller.
  void connectRos(const rclcpp::Node::SharedPtr & node, const ServiceCaller * caller);

private Q_SLOTS:
  void onStartRecording();
  void onStopRecording();
  void onMarkStopPoint();
  void onBrowse();
  void onLoad();

private:
  /// Call a Trigger service of the recorder and show the reply.
  void callRecorder(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client, bool start);
  /// Enable the recorder buttons unless a request is pending.
  void setBusy(bool busy);

  QPushButton * start_button_;
  QPushButton * stop_button_;
  QDoubleSpinBox * dwell_spin_;
  QPushButton * mark_button_;
  QLabel * record_label_;
  QLineEdit * file_edit_;
  QPushButton * browse_button_;
  QPushButton * load_button_;
  QLabel * load_label_;

  const ServiceCaller * caller_{nullptr};
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr start_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr stop_client_;
  rclcpp::Client<dharma_interfaces::srv::MarkStopPoint>::SharedPtr mark_client_;
  rclcpp::Client<dharma_interfaces::srv::LoadPath>::SharedPtr load_client_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr saved_sub_;
};

}  // namespace dharma_rviz
