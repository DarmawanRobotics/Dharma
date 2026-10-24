#pragma once

#include <map>
#include <optional>
#include <string>

#include <QString>
#include <QWidget>

#include "dharma_rviz/tuning/param_editor.hpp"
#include "dharma_rviz/tuning/wheel_guard.hpp"

namespace dharma_rviz
{

/// The editors of one node's parameters, grouped by prefix (general, the selected
/// implementation, the other sections); emits edited(name) on user edits.
class ParamForm : public QWidget
{
  Q_OBJECT

public:
  /// Build editors for params; groups of unselected implementations only when show_all.
  ParamForm(
    const std::map<std::string, ParamInfo> & params, const std::string & selector, bool show_all,
    QWidget * parent = nullptr);

  /// The value shown for name (empty with a reason in error when the text does not parse).
  std::optional<rclcpp::Parameter> value(const std::string & name, std::string & error) const;

Q_SIGNALS:
  void edited(const QString & name);

private:
  std::map<std::string, ParamInfo> params_;
  std::map<std::string, QWidget *> editors_;
  WheelGuard * guard_;
};

}  // namespace dharma_rviz
