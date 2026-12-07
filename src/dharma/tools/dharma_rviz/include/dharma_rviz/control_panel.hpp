#pragma once

#include <string>

#include <QLabel>
#include <QPushButton>

#include <dharma_interfaces/msg/control_status.hpp>
#include <dharma_interfaces/msg/localization_status.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/mission/goal_box.hpp"
#include "dharma_rviz/mission/navigation_box.hpp"
#include "dharma_rviz/mission/route_box.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

/// Mission panel: localization, route recording and loading, navigation and go-to.
/// control/status feeds the e-stop into the navigation and go-to sections; a banner says when
/// it is unknown or stale.
class ControlPanel : public RosPanel
{
  Q_OBJECT

public:
  explicit ControlPanel(QWidget * parent = nullptr);

protected:
  void setupRos() override;
  void onTick() override;

private Q_SLOTS:
  void onLocalize();

private:
  void onLocalizationStatus(const dharma_interfaces::msg::LocalizationStatus & msg);
  void onControlStatus(const dharma_interfaces::msg::ControlStatus & msg);

  QLabel * estop_label_;
  QPushButton * localize_button_;
  QLabel * localization_label_;
  QLabel * localize_reply_label_;
  RouteBox * route_box_;
  NavigationBox * navigation_box_;
  GoalBox * goal_box_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr localize_client_;
  rclcpp::Subscription<dharma_interfaces::msg::LocalizationStatus>::SharedPtr localization_sub_;
  rclcpp::Subscription<dharma_interfaces::msg::ControlStatus>::SharedPtr control_sub_;

  Staleness control_staleness_;
  bool estop_{false};
  std::string estop_text_;
  Staleness localization_staleness_;
  std::string localization_summary_;
};

}  // namespace dharma_rviz
