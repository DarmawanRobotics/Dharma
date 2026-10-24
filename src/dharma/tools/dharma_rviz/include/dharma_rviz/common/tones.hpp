#pragma once

#include <cstdint>
#include <string>

namespace dharma_rviz
{

/// Semantic colour of a status label.
enum class Tone {
  Neutral,  // idle, off, unknown
  Pending,  // a request is on its way
  Good,
  Info,  // finished
  Busy,  // working, waiting, limited
  Warn,
  Bad,
  Stale,  // no fresh value
};

/// Background colour of a tone ("#rrggbb").
std::string toneColor(Tone tone);

/// Qt style sheet of a status label in a tone.
std::string toneStyle(Tone tone);

/// Tone of a reply: Good when it succeeded, Bad otherwise.
Tone replyTone(bool success);

Tone navigationTone(uint8_t state);
Tone localizationTone(uint8_t state);
Tone plannerTone(uint8_t state);
Tone odometryTone(uint8_t state);
Tone fieldTone(uint8_t field);
Tone healthTone(uint8_t level);
Tone diagnosticTone(uint8_t level);

/// Tone of a battery charge fraction (0..1, NaN: Neutral).
Tone batteryTone(double fraction);

/// Tone of a motor temperature in degrees Celsius.
Tone temperatureTone(double celsius);

}  // namespace dharma_rviz
