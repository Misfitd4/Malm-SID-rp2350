#pragma once

#include <Arduino.h>

namespace ControlSurface {

enum class PotId : uint8_t {
  Cutoff,
  Resonance,
  PulseWidth,
  Detune,
  Volume,
  VcaRelease,
  VcaSustain,
  VcaDecay,
  VcaAttack,
  WavePreset,
  FilterType,
  Reverb,
  Glide,
  EnvAttack,
  EnvDecay,
  EnvSustain,
  ArpSpeed,
  ArpRange,
  ArpType,
  Lfo2Speed,
  Lfo2Delay,
  Lfo2Depth,
  Lfo2Wave,
  Lfo2Target,
  Lfo1Speed,
  Lfo1Delay,
  Lfo1Depth,
  Lfo1Wave,
  Lfo1Target,
  TableFilter,
  TableWave,
  TablePitch,
  TablePulseWidth,
  TableSpeed,
  Count
};

struct PotReading {
  bool changed;
  uint16_t out;
  uint16_t raw;
  uint16_t ema;
};

struct SwitchSnapshot {
  bool available;
  uint16_t rawBits;
  const char* sidChip;
  const char* polyphony;
  const char* arpeggiator;
  const char* envelope;
  const char* chorus;
  const char* lfo1;
  const char* lfo2;
};

bool begin();
void update();
void updateSwitchesOnly();
void rebasePots();

const PotReading& pot(PotId id);
const char* potName(PotId id);
float normalized(PotId id);
float volumeGain();
float glideMs();
float detuneCents();
const SwitchSnapshot& switches();

}  // namespace ControlSurface
