#pragma once

#include <string>

#include <QLabel>
#include <QProgressBar>

#include <dharma_interfaces/msg/health_status.hpp>
#include <dharma_interfaces/msg/odometry_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>

#include "dharma_rviz/cmd_vel_widget.hpp"
#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/ros_panel.hpp"

namespace dharma_rviz
{

/// Robot status: battery, motor temperature, the worst diagnostic of all publishers,
/// HealthStatus, OdometryStatus and the commanded velocity; values that stop arriving are greyed out.
class StatusPanel : public RosPanel
{
  Q_OBJECT

public:
  explicit StatusPanel(QWidget * parent = nullptr);

protected:
  void setupRos() override;
  void onTick() override;

private:
  void onBattery(const sensor_msgs::msg::BatteryState & msg);
  void onMotorTemperature(const std_msgs::msg::Float32MultiArray & msg);
  void onDiagnostics(const diagnostic_msgs::msg::DiagnosticArray & msg);
  void onHealth(const dharma_interfaces::msg::HealthStatus & msg);
  void onOdometry(const dharma_interfaces::msg::OdometryStatus & msg);
  void onCmdVel(const geometry_msgs::msg::Twist & msg);
  /// Show the worst fresh diagnostic.
  void showDiagnostics(double now_sec);

  QProgressBar * battery_bar_;
  QLabel * battery_label_;
  QLabel * motor_label_;
  QLabel * diagnostics_label_;
  QLabel * health_label_;
  QLabel * odometry_label_;
  CmdVelWidget * cmd_vel_widget_;
  QLabel * cmd_vel_label_;

  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr motor_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_sub_;
  rclcpp::Subscription<dharma_interfaces::msg::HealthStatus>::SharedPtr health_sub_;
  rclcpp::Subscription<dharma_interfaces::msg::OdometryStatus>::SharedPtr odometry_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;

  Staleness battery_staleness_;
  Staleness motor_staleness_;
  Staleness health_staleness_;
  Staleness odometry_staleness_;
  Staleness cmd_vel_staleness_;
  DiagnosticsBoard diagnostics_;
  bool diagnostics_seen_{false};
  std::string battery_text_;
  std::string motor_text_;
  std::string health_text_;
  std::string odometry_text_;
  std::string cmd_vel_text_;
};

}  // namespace dharma_rviz
