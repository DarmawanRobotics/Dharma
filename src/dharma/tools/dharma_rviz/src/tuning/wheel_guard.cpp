#include "dharma_rviz/tuning/wheel_guard.hpp"

#include <QApplication>
#include <QEvent>

namespace dharma_rviz
{

void WheelGuard::guard(QWidget * widget)
{
  widget->setFocusPolicy(Qt::StrongFocus);
  widget->installEventFilter(this);
}

bool WheelGuard::eventFilter(QObject * watched, QEvent * event)
{
  if (event->type() != QEvent::Wheel) {
    return QObject::eventFilter(watched, event);
  }
  auto * widget = qobject_cast<QWidget *>(watched);
  if (widget == nullptr || widget->hasFocus()) {
    return false;  // focused: the wheel edits the value
  }
  // Not focused: hand the wheel to the parent so the scroll area scrolls.
  if (widget->parentWidget() != nullptr) {
    QApplication::sendEvent(widget->parentWidget(), event);
  }
  return true;
}

}  // namespace dharma_rviz
