#include "dharma_rviz/common/staleness.hpp"

#include <diagnostic_msgs/msg/diagnostic_status.hpp>

namespace dharma_rviz
{

Staleness::Staleness(double timeout_sec) : timeout_sec_(timeout_sec) {}

void Staleness::touch(double now_sec) { last_sec_ = now_sec; }

bool Staleness::seen() const { return last_sec_.has_value(); }

bool Staleness::stale(double now_sec) const
{
  return !last_sec_ || now_sec - *last_sec_ > timeout_sec_;
}

std::optional<double> Staleness::age(double now_sec) const
{
  if (!last_sec_) {
    return std::nullopt;
  }
  return now_sec - *last_sec_;
}

int diagnosticSeverity(uint8_t level)
{
  using M = diagnostic_msgs::msg::DiagnosticStatus;
  switch (level) {
    case M::OK:
      return 0;
    case M::WARN:
      return 1;
    case M::STALE:
      return 2;
    default:  // ERROR and anything unexpected
      return 3;
  }
}

DiagnosticsBoard::DiagnosticsBoard(double timeout_sec) : timeout_sec_(timeout_sec) {}

void DiagnosticsBoard::update(
  const std::string & name, uint8_t level, const std::string & message, double now_sec)
{
  slots_[name] = Slot{DiagnosticEntry{name, level, message}, now_sec};
}

bool DiagnosticsBoard::isFresh(const Slot & slot, double now_sec) const
{
  return now_sec - slot.stamp_sec <= timeout_sec_;
}

std::optional<DiagnosticEntry> DiagnosticsBoard::worst(double now_sec) const
{
  std::optional<DiagnosticEntry> result;
  for (const auto & [name, slot] : slots_) {
    (void)name;
    if (!isFresh(slot, now_sec)) {
      continue;
    }
    if (!result || diagnosticSeverity(slot.entry.level) > diagnosticSeverity(result->level)) {
      result = slot.entry;
    }
  }
  return result;
}

int DiagnosticsBoard::problems(double now_sec) const
{
  int count = 0;
  for (const auto & [name, slot] : slots_) {
    (void)name;
    if (isFresh(slot, now_sec) && slot.entry.level != diagnostic_msgs::msg::DiagnosticStatus::OK) {
      ++count;
    }
  }
  return count;
}

int DiagnosticsBoard::fresh(double now_sec) const
{
  int count = 0;
  for (const auto & [name, slot] : slots_) {
    (void)name;
    count += isFresh(slot, now_sec) ? 1 : 0;
  }
  return count;
}

}  // namespace dharma_rviz
