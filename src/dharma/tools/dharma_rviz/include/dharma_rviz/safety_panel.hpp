#pragma once

#include <string>

#include <QLabel>
#include <QLineEdit>
#include <QPushButton>

#include <dharma_interfaces/msg/control_status.hpp>
#include <dharma_interfaces/srv/set_mode.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

/// Safety panel: E-STOP (always enabled; calls control/estop/engage and also publishes
/// control/estop_request so a service not discovered yet cannot hold up the stop), release,
/// AUTO / REMOTE mode and ControlStatus (mode, remote source, e-stop reasons, armed,
/// protective field, clearance, speed scale).
class SafetyPanel : public RosPanel
{
  Q_OBJECT

public:
  explicit SafetyPanel(QWidget * parent = nullptr);

protected:
  void setupRos() override;
  void onTick() override;

private Q_SLOTS:
  void onEngage();
  void onRelease();
  void onSetMode(const std::string & mode);

private:
  void onStatus(const dharma_interfaces::msg::ControlStatus & msg);

  QPushButton * estop_button_;
  QPushButton * release_button_;
  QPushButton * auto_button_;
  QPushButton * remote_button_;
  QLineEdit * source_edit_;
  QLabel * estop_label_;
  QLabel * mode_label_;
  QLabel * field_label_;
  QLabel * reply_label_;

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr engage_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr release_client_;
  rclcpp::Client<dharma_interfaces::srv::SetMode>::SharedPtr mode_client_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr estop_request_pub_;
  rclcpp::Subscription<dharma_interfaces::msg::ControlStatus>::SharedPtr status_sub_;

  Staleness staleness_;
  std::string estop_text_;
  std::string mode_text_;
  std::string field_text_;
};

}  // namespace dharma_rviz
