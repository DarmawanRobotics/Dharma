#pragma once

#include <QObject>
#include <QWidget>

namespace dharma_rviz
{

/// Event filter: a spin box or combo box only takes the mouse wheel once it has focus
/// (clicked or tabbed into); otherwise the wheel scrolls the form instead of editing a value.
class WheelGuard : public QObject
{
  Q_OBJECT

public:
  explicit WheelGuard(QObject * parent = nullptr) : QObject(parent) {}

  /// Give widget StrongFocus (no focus from the wheel) and filter its wheel events.
  void guard(QWidget * widget);

protected:
  bool eventFilter(QObject * watched, QEvent * event) override;
};

}  // namespace dharma_rviz
