#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>

namespace dharma_rviz
{

/// Seconds after which a status value is shown as stale.
constexpr double kDefaultStaleSec = 3.0;

/// Tracks when a value was last received; times are steady-clock seconds.
class Staleness
{
public:
  explicit Staleness(double timeout_sec = kDefaultStaleSec);

  /// Record a fresh value at now_sec.
  void touch(double now_sec);

  /// True once a value was received.
  bool seen() const;

  /// True when no value arrived for longer than the timeout (or never).
  bool stale(double now_sec) const;

  /// Seconds since the last value (empty if never).
  std::optional<double> age(double now_sec) const;

private:
  double timeout_sec_;
  std::optional<double> last_sec_;
};

/// One entry of the diagnostics board.
struct DiagnosticEntry
{
  std::string name;
  uint8_t level;
  std::string message;
};

/// Latest status of every diagnostic name across all publishers; reports the worst fresh one.
class DiagnosticsBoard
{
public:
  explicit DiagnosticsBoard(double timeout_sec = kDefaultStaleSec);

  /// Record one DiagnosticStatus received at now_sec.
  void update(const std::string & name, uint8_t level, const std::string & message, double now_sec);

  /// The worst status among those received within the timeout (ERROR > STALE > WARN > OK).
  std::optional<DiagnosticEntry> worst(double now_sec) const;

  /// Fresh statuses that are not OK.
  int problems(double now_sec) const;

  /// Fresh statuses.
  int fresh(double now_sec) const;

private:
  struct Slot
  {
    DiagnosticEntry entry;
    double stamp_sec;
  };

  bool isFresh(const Slot & slot, double now_sec) const;

  double timeout_sec_;
  std::map<std::string, Slot> slots_;
};

/// Severity rank of a diagnostic level for "worst" comparisons (ERROR > STALE > WARN > OK).
int diagnosticSeverity(uint8_t level);

}  // namespace dharma_rviz
