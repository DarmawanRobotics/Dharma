#pragma once

#include <chrono>
#include <string>

#include <QLabel>
#include <QPushButton>

#include <dharma_interfaces/msg/localization_status.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

/// Fiducial tools: record tag poses in the map frame and localize from a visible tag.
/// Buttons are disabled while a call runs and come back on the reply or after a timeout.
class TagPanel : public RosPanel
{
  Q_OBJECT

public:
  explicit TagPanel(QWidget * parent = nullptr);

protected:
  void setupRos() override;
  void onTick() override;

private Q_SLOTS:
  void onRecordTags();
  void onLocalize();

private:
  /// Call a Trigger service, disabling the buttons until it answers or times out.
  void callTrigger(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client, const std::string & busy_text,
    std::chrono::milliseconds timeout);
  void setBusy(bool busy);

  QPushButton * record_button_;
  QPushButton * localize_button_;
  QLabel * localization_label_;
  QLabel * result_label_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr record_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr localize_client_;
  rclcpp::Subscription<dharma_interfaces::msg::LocalizationStatus>::SharedPtr localization_sub_;

  Staleness staleness_;
  std::string localization_text_;
};

}  // namespace dharma_rviz
