#pragma once

#include <string>

#include <QDoubleSpinBox>
#include <QGroupBox>
#include <QLabel>
#include <QPushButton>

#include <dharma_interfaces/msg/planner_status.hpp>
#include <dharma_interfaces/srv/go_to.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "dharma_rviz/common/staleness.hpp"
#include "dharma_rviz/service_caller.hpp"

namespace dharma_rviz
{

/// Go to a map pose: planner/go_to and planner/cancel with PlannerStatus. RViz's 2D Goal Pose
/// tool (goal_pose) only fills in the pose, and only a pose in the planner's map frame (the
/// planner/status header frame); Go sends it. Go is disabled during the e-stop.
class GoalBox : public QGroupBox
{
  Q_OBJECT

public:
  explicit GoalBox(QWidget * parent = nullptr);

  /// Create clients and subscriptions on node; calls go through caller.
  void connectRos(const rclcpp::Node::SharedPtr & node, const ServiceCaller * caller);

  /// The e-stop as reported by control/status.
  void setEstop(bool estop);

  /// Grey out a status that stopped arriving.
  void tick(double now_sec);

private Q_SLOTS:
  void onGo();
  void onCancel();

private:
  void onStatus(const dharma_interfaces::msg::PlannerStatus & msg);
  void onGoalPose(const geometry_msgs::msg::PoseStamped & msg);

  QDoubleSpinBox * x_spin_;
  QDoubleSpinBox * y_spin_;
  QDoubleSpinBox * yaw_spin_;
  QPushButton * go_button_;
  QPushButton * cancel_button_;
  QLabel * status_label_;
  QLabel * reply_label_;

  const ServiceCaller * caller_{nullptr};
  rclcpp::Client<dharma_interfaces::srv::GoTo>::SharedPtr go_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cancel_client_;
  rclcpp::Subscription<dharma_interfaces::msg::PlannerStatus>::SharedPtr status_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;

  Staleness staleness_;
  std::string summary_;
  /// The planner's map frame, from the planner/status header; "map" until the first status.
  std::string map_frame_{"map"};
  bool map_frame_known_{false};
  bool estop_{false};
  bool pending_{false};
};

}  // namespace dharma_rviz
