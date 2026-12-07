#pragma once

#include <cstdint>

#include <QGroupBox>
#include <QLabel>
#include <QPushButton>

#include <dharma_interfaces/msg/navigation_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/service_caller.hpp"

namespace dharma_rviz
{

/// navigation/start|stop|pause|resume and NavigationStatus (state, progress, pause reasons).
/// Start and Resume are disabled while control/status reports the e-stop; Stop never is.
class NavigationBox : public QGroupBox
{
  Q_OBJECT

public:
  explicit NavigationBox(QWidget * parent = nullptr);

  /// Create clients and the status subscription on node; calls go through caller.
  void connectRos(const rclcpp::Node::SharedPtr & node, const ServiceCaller * caller);

  /// The e-stop as reported by control/status.
  void setEstop(bool estop);

  /// Grey out a status that stopped arriving.
  void tick(double now_sec);

private:
  using Trigger = std_srvs::srv::Trigger;

  void onStatus(const dharma_interfaces::msg::NavigationStatus & msg);
  void call(const rclcpp::Client<Trigger>::SharedPtr & client, const std::string & action);
  void updateButtons();

  QPushButton * start_button_;
  QPushButton * stop_button_;
  QPushButton * pause_button_;
  QPushButton * resume_button_;
  QLabel * state_label_;
  QLabel * message_label_;
  QLabel * reply_label_;

  const ServiceCaller * caller_{nullptr};
  rclcpp::Client<Trigger>::SharedPtr start_client_;
  rclcpp::Client<Trigger>::SharedPtr stop_client_;
  rclcpp::Client<Trigger>::SharedPtr pause_client_;
  rclcpp::Client<Trigger>::SharedPtr resume_client_;
  rclcpp::Subscription<dharma_interfaces::msg::NavigationStatus>::SharedPtr status_sub_;

  Staleness staleness_;
  std::string summary_;
  bool known_{false};
  uint8_t state_{dharma_interfaces::msg::NavigationStatus::INACTIVE};
  bool estop_{false};
};

}  // namespace dharma_rviz
