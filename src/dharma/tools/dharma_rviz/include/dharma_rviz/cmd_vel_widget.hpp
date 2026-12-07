#pragma once

#include <QWidget>

namespace dharma_rviz
{
/// Radar-style readout of a Twist: linear x / y as a dot, angular z as an arc.
class CmdVelWidget : public QWidget
{
  Q_OBJECT

public:
  explicit CmdVelWidget(QWidget * parent = nullptr);

  /// Show a command (m/s, m/s, rad/s) and repaint.
  void setValues(double linear_x, double linear_y, double angular_z);

protected:
  void paintEvent(QPaintEvent * event) override;

private:
  double linear_x_ = 0.0;
  double linear_y_ = 0.0;
  double angular_z_ = 0.0;

  // Display full scale only (values beyond it are drawn at the rim).
  double max_linear_ = 1.0;   // m/s
  double max_angular_ = 2.0;  // rad/s
};

}  // namespace dharma_rviz
