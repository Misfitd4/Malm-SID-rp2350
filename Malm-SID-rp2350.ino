#include <Arduino.h>
#include <MIDI.h>
#include <math.h>

#include "control_surface.h"
#include "malm_hardware.h"
#include "src/sid_engine.h"

#if defined(ARDUINO_ARCH_RP2040)
#include <I2S.h>
#include <pico/mutex.h>
#if !defined(USE_TINYUSB)
#error "RP2350 USB MIDI path expects Arduino-Pico with Tools->USB Stack set to Adafruit TinyUSB."
#endif
#include <Adafruit_TinyUSB.h>
#endif

namespace {

#if defined(ARDUINO_ARCH_RP2040)
bool core1_separate_stack = true;
bool core1_disable_systick = true;
Adafruit_USBD_MIDI usbMidiDevice;
MIDI_CREATE_INSTANCE(Adafruit_USBD_MIDI, usbMidiDevice, panelUsbMidi);
I2S rpAudioOut(OUTPUT);
mutex_t sidMutex;
mutex_t sidCommandMutex;
volatile bool rpAudioCoreStartRequested = false;
volatile bool rpAudioInitComplete = false;
bool rpAudioReady = false;
#endif

constexpr uint32_t kSerialBaud = 115200;
constexpr uint32_t kControlPollMs = 12;
constexpr uint32_t kModRefreshMs = 6;
constexpr int kAudioSampleRate = 44100;
constexpr size_t kAudioFramesPerService = 96;
constexpr size_t kAudioRenderBatchFrames = 48;
constexpr size_t kAudioBufferCount = 4;
constexpr size_t kAudioBufferWords = 128;
constexpr uint32_t kAudioIdleSleepUs = 32;
constexpr uint32_t kAudioWakeThresholdBytes = 128;
constexpr size_t kSidCommandQueueCapacity = 512;
constexpr size_t kSidCommandDrainBatch = 48;
constexpr uint32_t kMidiLedPulseMs = 40;
constexpr uint32_t kSerialSidIdleMs = 15000;
constexpr uint32_t kSerialQueueCapacity = 4096;
constexpr uint32_t kSidEngineQueueHighWater = 256;
constexpr uint8_t kSerialTimedEventSize = 4;
constexpr uint8_t kSidDelayAddr = 0xFFu;
constexpr uint8_t kSidSerialChipMask = 0x03u;
constexpr size_t kMaxSerialBytesPerLoop = 1024;
constexpr size_t kMaxSerialQueueEventsPerLoop = 256;
constexpr size_t kMaxSidEngineEventsPerLoop = 256;
constexpr bool kPanelDebug = false;
constexpr float kSidPanelMaxVolume = 2.0f;
constexpr uint8_t kLiveVoiceCount = 3;
constexpr uint8_t kNoteStackSize = 16;
constexpr uint8_t kNoMidiNote = 0xFFu;
constexpr uint32_t kDefaultArpStepMs = 110;
constexpr uint16_t kDetuneOffThreshold = 384;
constexpr uint16_t kDetuneOctaveSpreadCenter = 2048;
constexpr uint16_t kDetuneOctaveSpreadDeadband = 82;
constexpr float kMaxUnisonDetuneCents = 15.0f;
constexpr float kPitchLfoMaxCents = 120.0f;
constexpr float kCutoffLfoMaxNorm = 0.35f;
constexpr float kPulseWidthLfoMaxNorm = 0.30f;
constexpr float kDetuneLfoMaxCents = 18.0f;
constexpr float kPitchEnvMaxCents = 1200.0f;
constexpr float kFilterEnvMaxNorm = 0.55f;

enum class RuntimeMode : uint8_t {
  MidiPanel,
  SerialSidCompat,
};

enum class DebugEventSource : uint8_t {
  Midi,
  ControlSurfacePot,
  ControlSurfaceMode,
};

enum class PerformanceMode : uint8_t {
  Unison,
  Arp,
  Poly,
};

enum class ArpSwitchMode : uint8_t {
  Hold,
  Sync,
  Single,
};

enum class EnvelopeTarget : uint8_t {
  Off,
  Filter,
  Pitch,
};

enum class LfoSwitchMode : uint8_t {
  Off,
  On,
  Sync,
};

enum class LfoTarget : uint8_t {
  Pitch,
  PulseWidth,
  Waveform,
  Cutoff,
  Detune,
};

enum class LfoWaveform : uint8_t {
  Triangle,
  SawForward,
  SawReverse,
  Square,
  Random,
};

enum class ArpPattern : uint8_t {
  Up,
  Down,
  UpDown,
  DownUp,
  UpDownExclusive,
  AsPlayed,
  AsPlayedReverse,
  Random,
};

struct SerialSidEvent {
  uint32_t deltaCycles = 0;
  uint8_t addr = 0;
  uint8_t value = 0;
};

struct NoteStackEntry {
  uint8_t note = kNoMidiNote;
  uint8_t velocity = 0;
};

struct ArpNoteState {
  uint8_t note = kNoMidiNote;
  uint8_t velocity = 0;
  uint32_t order = 0;
  bool pressed = false;
};

struct PanelLfo {
  LfoSwitchMode mode = LfoSwitchMode::Off;
  LfoTarget target = LfoTarget::Pitch;
  LfoWaveform waveform = LfoWaveform::Triangle;
  float rateHz = 1.0f;
  float depth = 0.0f;
  float delaySeconds = 0.0f;
  float phase = 0.0f;
  float currentValue = 0.0f;
  float lastRandomValue = 0.0f;
  uint32_t triggerMicros = 0;
  uint32_t lastUpdateMicros = 0;
};

struct ModEnvelope {
  enum class Stage : uint8_t {
    Idle,
    Attack,
    Decay,
    Sustain,
    Release,
  };

  Stage stage = Stage::Idle;
  float level = 0.0f;
  uint32_t lastUpdateMicros = 0;
};

struct VoiceRuntime {
  uint8_t note = kNoMidiNote;
  uint8_t velocity = 0;
  bool assigned = false;
  bool held = false;
  float currentHz = 0.0f;
  float targetHz = 0.0f;
};

enum class SidCommandType : uint8_t {
  SyncGlobals,
  SyncPatch,
  SilenceVoice,
  ReleaseVoice,
  TriggerVoice,
  SetVoiceFrequency,
};

struct SidCommand {
  SidCommandType type = SidCommandType::SyncPatch;
  uint8_t voice = 0;
  uint8_t note = 0;
  uint8_t velocity = 0;
  uint8_t flags = 0;
  uint8_t waveform = 0;
  uint8_t attack = 0;
  uint8_t decay = 0;
  uint8_t sustain = 0;
  uint8_t release = 0;
  uint8_t resonance = 0;
  uint8_t filterMode = 0;
  uint16_t pulseWidth = 0;
  uint16_t cutoff = 0;
  float frequencyHz = 0.0f;
  float masterVolume = 0.0f;
  float stereoBlend = 0.0f;
};

struct SyncDivision {
  uint8_t pulses;
  const char* label;
};

constexpr SyncDivision kArpSyncDivisions[] = {
    {96, "1/1"},
    {48, "1/2"},
    {36, "1/2T"},
    {24, "1/4"},
    {18, "1/4T"},
    {12, "1/8"},
    {9,  "1/8T"},
    {6,  "1/16"},
    {4,  "1/16T"},
    {3,  "1/32"},
    {2,  "1/32T"},
    {1,  "1/64"},
};

RuntimeMode runtimeMode = RuntimeMode::MidiPanel;
uint32_t midiLedPulseUntilMs = 0;
uint32_t lastControlPollMs = 0;
uint32_t lastSerialSidRxMs = 0;
uint32_t lastModRefreshMs = 0;
uint16_t lastSwitchBits = 0xFFFFu;
uint8_t serialProbeBuffer[kSerialTimedEventSize];
uint8_t serialProbeCount = 0;
SerialSidEvent serialQueue[kSerialQueueCapacity];
uint32_t serialQueueHead = 0;
uint32_t serialQueueTail = 0;
uint32_t serialQueueCount = 0;
uint32_t serialQueueDropped = 0;
uint32_t serialDelayCarryCycles = 0;
bool serialSidSawCdcConnection = false;
bool serialSidLastCdcConnected = false;
bool usbReenumerationRequested = false;
SidCommand sidCommandQueue[kSidCommandQueueCapacity];
uint16_t sidCommandHead = 0;
uint16_t sidCommandTail = 0;
uint16_t sidCommandCount = 0;
uint32_t sidCommandDropped = 0;

uint8_t baseWaveIndex = 1;
uint8_t currentWaveform = 0x20u;
uint16_t basePulseWidth = 0x0800u;
uint16_t currentPulseWidth = 0x0800u;
uint8_t currentAttack = 0x1u;
uint8_t currentDecay = 0x1u;
uint8_t currentSustain = 0xFu;
uint8_t currentRelease = 0x4u;
uint16_t baseFilterCutoff = 0u;
uint16_t currentFilterCutoff = 0u;
uint8_t baseFilterResonance = 0u;
uint8_t currentFilterResonance = 0u;
uint8_t currentFilterMode = 0u;
float currentMasterVolume = 1.25f;
float currentStereoBlend = 0.0f;
bool currentUse6581 = false;
bool currentSplitStereo = false;
bool stereoControlsLatched = false;
float latchedStereoBlend = 0.0f;
bool latchedSplitStereo = false;
float currentGlideMs = 0.0f;
float unisonDetuneCents = 0.0f;
bool unisonOctaveSpreadEnabled = false;
PerformanceMode currentPerformanceMode = PerformanceMode::Unison;
ArpSwitchMode currentArpSwitchMode = ArpSwitchMode::Single;
EnvelopeTarget currentEnvelopeTarget = EnvelopeTarget::Off;
PanelLfo panelLfos[2];
float currentLfoContrib[2] = {0.0f, 0.0f};
ModEnvelope modEnvelope;
float currentEnvPitchCents = 0.0f;
float currentEnvFilterNorm = 0.0f;
VoiceRuntime voices[kLiveVoiceCount];
NoteStackEntry noteStack[kNoteStackSize];
uint8_t noteCount = 0;
ArpNoteState arpNotePool[kNoteStackSize];
uint8_t arpNotePoolCount = 0;
uint8_t arpSequence[kNoteStackSize * 4];
uint8_t arpStepIndex = 0;
uint8_t arpSingleStepsRemaining = 0;
bool arpSingleAwaitingStop = false;
uint32_t arpOrderCounter = 0;
uint32_t lastArpStepMs = 0;
float currentArpRateHz = 1000.0f / static_cast<float>(kDefaultArpStepMs);
uint8_t currentArpRangeOctaves = 1;
ArpPattern currentArpPattern = ArpPattern::Up;
uint8_t currentArpSyncSubdivision = 3;
uint8_t currentArpSyncPulses = 24;

template <typename Fn>
void withSidLock(Fn&& fn) {
#if defined(ARDUINO_ARCH_RP2040)
  mutex_enter_blocking(&sidMutex);
  fn();
  mutex_exit(&sidMutex);
#else
  fn();
#endif
}

template <typename Fn>
auto withSidLockResult(Fn&& fn) -> decltype(fn()) {
#if defined(ARDUINO_ARCH_RP2040)
  mutex_enter_blocking(&sidMutex);
  auto result = fn();
  mutex_exit(&sidMutex);
  return result;
#else
  return fn();
#endif
}

template <typename Fn>
void withSidCommandQueueLock(Fn&& fn) {
#if defined(ARDUINO_ARCH_RP2040)
  mutex_enter_blocking(&sidCommandMutex);
  fn();
  mutex_exit(&sidCommandMutex);
#else
  fn();
#endif
}

bool queueSidCommand(const SidCommand& command) {
  bool queued = false;
  withSidCommandQueueLock([&]() {
    if (sidCommandCount >= kSidCommandQueueCapacity) {
      ++sidCommandDropped;
      return;
    }
    sidCommandQueue[sidCommandTail] = command;
    sidCommandTail = static_cast<uint16_t>((sidCommandTail + 1u) % kSidCommandQueueCapacity);
    ++sidCommandCount;
    queued = true;
  });
  return queued;
}

size_t drainSidCommands(SidCommand* out, size_t maxCommands) {
  size_t count = 0;
  withSidCommandQueueLock([&]() {
    while (count < maxCommands && sidCommandCount > 0) {
      out[count++] = sidCommandQueue[sidCommandHead];
      sidCommandHead = static_cast<uint16_t>((sidCommandHead + 1u) % kSidCommandQueueCapacity);
      --sidCommandCount;
    }
  });
  return count;
}

void applySidCommandLocked(const SidCommand& command) {
  switch (command.type) {
    case SidCommandType::SyncGlobals:
      sid_engine_set_master_volume(command.masterVolume);
      sid_engine_set_channel_models((command.flags & 0x01u) != 0, (command.flags & 0x01u) != 0);
      sid_engine_set_split_channels((command.flags & 0x02u) != 0);
      sid_engine_set_stereo_blend(command.stereoBlend);
      break;
    case SidCommandType::SyncPatch:
      sid_engine_set_waveform(command.waveform);
      sid_engine_set_pulse_width(command.pulseWidth);
      sid_engine_set_adsr(command.attack, command.decay, command.sustain, command.release);
      sid_engine_set_filter(command.cutoff, command.resonance, command.filterMode);
      break;
    case SidCommandType::SilenceVoice:
      sid_engine_silence_voice(command.voice);
      break;
    case SidCommandType::ReleaseVoice:
      sid_engine_release_voice(command.voice);
      break;
    case SidCommandType::TriggerVoice:
      sid_engine_trigger_voice(command.voice, command.note, command.velocity);
      sid_engine_set_voice_frequency_hz(command.voice, command.frequencyHz);
      break;
    case SidCommandType::SetVoiceFrequency:
      sid_engine_set_voice_frequency_hz(command.voice, command.frequencyHz);
      break;
  }
}

void serviceQueuedSidCommands() {
  SidCommand batch[kSidCommandDrainBatch];
  const size_t count = drainSidCommands(batch, kSidCommandDrainBatch);
  for (size_t i = 0; i < count; ++i) {
    applySidCommandLocked(batch[i]);
  }
}

float clamp01(float value) {
  if (value < 0.0f) return 0.0f;
  if (value > 1.0f) return 1.0f;
  return value;
}

float noteToHz(uint8_t note, float cents = 0.0f) {
  return 440.0f * powf(2.0f, ((static_cast<int>(note) - 69) / 12.0f) + (cents / 1200.0f));
}

void noteMidiActivity() {
  midiLedPulseUntilMs = millis() + kMidiLedPulseMs;
  digitalWrite(LED_BUILTIN, LOW);
}

void updateStatusLed(uint32_t now) {
  digitalWrite(LED_BUILTIN, now < midiLedPulseUntilMs ? LOW : HIGH);
}

const char* sourcePrefix(DebugEventSource source) {
  switch (source) {
    case DebugEventSource::Midi:
      return "[MID]";
    case DebugEventSource::ControlSurfacePot:
      return "[CSP]";
    case DebugEventSource::ControlSurfaceMode:
    default:
      return "[CSM]";
  }
}

const char* sidWaveName(uint8_t waveform) {
  if (waveform & 0x80u) return "noise";
  if (waveform & 0x40u) return "pulse";
  if (waveform & 0x20u) return "saw";
  if (waveform & 0x10u) return "tri";
  return "off";
}

const char* sidFilterName(uint8_t mode) {
  switch (mode & 0x07u) {
    case 0x00: return "off";
    case 0x01: return "lp";
    case 0x02: return "bp";
    case 0x03: return "lp+bp";
    case 0x04: return "hp";
    case 0x05: return "lp+hp";
    case 0x06: return "bp+hp";
    case 0x07:
    default: return "lp+bp+hp";
  }
}

const char* runtimeModeName() {
  return runtimeMode == RuntimeMode::MidiPanel ? "midi" : "vice";
}

const char* potDebugLabel(ControlSurface::PotId id) {
  switch (id) {
    case ControlSurface::PotId::WavePreset: return "wave";
    case ControlSurface::PotId::PulseWidth: return "pulsewidth";
    case ControlSurface::PotId::Detune: return "detune";
    case ControlSurface::PotId::Volume: return "volume";
    case ControlSurface::PotId::Cutoff: return "cutoff";
    case ControlSurface::PotId::Resonance: return "resonance";
    case ControlSurface::PotId::FilterType: return "filtertype";
    case ControlSurface::PotId::Glide: return "glide";
    case ControlSurface::PotId::Reverb: return "stereo";
    case ControlSurface::PotId::VcaAttack: return "attack";
    case ControlSurface::PotId::VcaDecay: return "decay";
    case ControlSurface::PotId::VcaSustain: return "sustain";
    case ControlSurface::PotId::VcaRelease: return "release";
    case ControlSurface::PotId::EnvAttack: return "env-attack";
    case ControlSurface::PotId::EnvDecay: return "env-decay";
    case ControlSurface::PotId::EnvSustain: return "env-sustain";
    case ControlSurface::PotId::ArpSpeed: return "arp-speed";
    case ControlSurface::PotId::ArpRange: return "arp-range";
    case ControlSurface::PotId::ArpType: return "arp-type";
    case ControlSurface::PotId::Lfo1Speed:
    case ControlSurface::PotId::Lfo1Delay:
    case ControlSurface::PotId::Lfo1Depth:
    case ControlSurface::PotId::Lfo1Wave:
    case ControlSurface::PotId::Lfo1Target:
      return "lfo1";
    case ControlSurface::PotId::Lfo2Speed:
    case ControlSurface::PotId::Lfo2Delay:
    case ControlSurface::PotId::Lfo2Depth:
    case ControlSurface::PotId::Lfo2Wave:
    case ControlSurface::PotId::Lfo2Target:
      return "lfo2";
    default:
      return nullptr;
  }
}

uint8_t waveformFromIndex(int index) {
  switch (index) {
    case 0: return 0x10u;
    case 1: return 0x20u;
    case 2: return 0x40u;
    case 3:
    default: return 0x80u;
  }
}

uint8_t waveformFromPot(const ControlSurface::PotReading& reading) {
  const uint32_t scaled = static_cast<uint32_t>(reading.out) * 4u;
  return waveformFromIndex(static_cast<int>(scaled / 4096u));
}

uint8_t waveIndexFromPot(const ControlSurface::PotReading& reading) {
  const uint32_t scaled = static_cast<uint32_t>(reading.out) * 4u;
  uint8_t index = static_cast<uint8_t>(scaled / 4096u);
  return index > 3u ? 3u : index;
}

float stereoBlendFromPot(const ControlSurface::PotReading& reading) {
  const float norm = static_cast<float>(reading.out) / 4095.0f;
  return norm * 0.5f;
}

float masterVolumeFromPanel() {
  return ControlSurface::volumeGain() * kSidPanelMaxVolume;
}

float mapLfoRateFromPot(uint16_t value) {
  constexpr float kMinRate = 0.05f;
  constexpr float kMaxRate = 20.0f;
  const float norm = static_cast<float>(value) / 4095.0f;
  return kMinRate * powf(kMaxRate / kMinRate, norm);
}

float mapLfoDelayFromPot(uint16_t value) {
  constexpr float kMaxDelaySeconds = 2.5f;
  return (static_cast<float>(value) / 4095.0f) * kMaxDelaySeconds;
}

float mapLfoDepthFromPot(uint16_t value) {
  return static_cast<float>(value) / 4095.0f;
}

LfoTarget decodeLfoTarget(uint16_t value) {
  switch (value) {
    case 0: return LfoTarget::Pitch;
    case 1: return LfoTarget::PulseWidth;
    case 2: return LfoTarget::Waveform;
    case 3: return LfoTarget::Cutoff;
    case 4:
    default: return LfoTarget::Detune;
  }
}

LfoWaveform decodeLfoWaveformValue(uint16_t value) {
  switch (value) {
    case 0: return LfoWaveform::Triangle;
    case 1: return LfoWaveform::SawForward;
    case 2: return LfoWaveform::SawReverse;
    case 3: return LfoWaveform::Square;
    case 4:
    default: return LfoWaveform::Random;
  }
}

PerformanceMode decodePerformanceMode(const ControlSurface::SwitchSnapshot& switches) {
  if (strcmp(switches.polyphony, "arp") == 0) return PerformanceMode::Arp;
  if (strcmp(switches.polyphony, "poly") == 0) return PerformanceMode::Poly;
  return PerformanceMode::Unison;
}

ArpSwitchMode decodeArpSwitchMode(const ControlSurface::SwitchSnapshot& switches) {
  if (strcmp(switches.arpeggiator, "hold") == 0) return ArpSwitchMode::Hold;
  if (strcmp(switches.arpeggiator, "sync") == 0) return ArpSwitchMode::Sync;
  return ArpSwitchMode::Single;
}

EnvelopeTarget decodeEnvelopeTarget(const ControlSurface::SwitchSnapshot& switches) {
  if (strcmp(switches.envelope, "filter") == 0) return EnvelopeTarget::Filter;
  if (strcmp(switches.envelope, "pitch") == 0) return EnvelopeTarget::Pitch;
  return EnvelopeTarget::Off;
}

LfoSwitchMode decodeLfoMode(const char* label) {
  if (label != nullptr && strcmp(label, "on") == 0) return LfoSwitchMode::On;
  if (label != nullptr && strcmp(label, "sync") == 0) return LfoSwitchMode::Sync;
  return LfoSwitchMode::Off;
}

float mapArpRateFromPot(uint16_t value) {
  const float norm = static_cast<float>(value) / 100.0f;
  const float minHz = 0.25f;
  const float maxHz = 24.0f;
  float rate = minHz * powf(maxHz / minHz, norm);
  if (rate < minHz) rate = minHz;
  if (rate > maxHz) rate = maxHz;
  return rate;
}

uint8_t mapArpSubdivisionIndexFromPot(uint16_t value) {
  constexpr uint8_t kMinSubdivision = 3;
  constexpr uint8_t kMaxSubdivision = 11;
  constexpr uint8_t kRange = kMaxSubdivision - kMinSubdivision + 1;
  if (value >= 99) {
    return kMaxSubdivision;
  }
  uint32_t scaled = static_cast<uint32_t>(value) * kRange + 50U;
  uint8_t index = static_cast<uint8_t>(scaled / 100U) + kMinSubdivision;
  if (index > kMaxSubdivision) {
    index = kMaxSubdivision;
  }
  return index;
}

uint8_t mapArpRangeOctavesFromPot(uint16_t value) {
  uint8_t octaves = static_cast<uint8_t>(value + 1U);
  if (octaves < 1) octaves = 1;
  if (octaves > 4) octaves = 4;
  return octaves;
}

ArpPattern decodeArpPatternFromPot(uint16_t value) {
  switch (value) {
    case 0: return ArpPattern::Up;
    case 1: return ArpPattern::Down;
    case 2: return ArpPattern::UpDown;
    case 3: return ArpPattern::DownUp;
    case 4: return ArpPattern::UpDownExclusive;
    case 5: return ArpPattern::AsPlayed;
    case 6: return ArpPattern::AsPlayedReverse;
    case 7:
    default: return ArpPattern::Random;
  }
}

void syncSidGlobals() {
  SidCommand command = {};
  command.type = SidCommandType::SyncGlobals;
  command.masterVolume = currentMasterVolume;
  command.stereoBlend = currentStereoBlend;
  if (currentUse6581) {
    command.flags |= 0x01u;
  }
  if (currentSplitStereo) {
    command.flags |= 0x02u;
  }
  queueSidCommand(command);
}

void syncSidPatchLocked() {
  sid_engine_set_waveform(currentWaveform);
  sid_engine_set_pulse_width(currentPulseWidth);
  sid_engine_set_adsr(currentAttack, currentDecay, currentSustain, currentRelease);
  sid_engine_set_filter(currentFilterCutoff, currentFilterResonance, currentFilterMode);
}

void syncSidPatch() {
  if (runtimeMode != RuntimeMode::MidiPanel) {
    return;
  }
  SidCommand command = {};
  command.type = SidCommandType::SyncPatch;
  command.waveform = currentWaveform;
  command.pulseWidth = currentPulseWidth;
  command.attack = currentAttack;
  command.decay = currentDecay;
  command.sustain = currentSustain;
  command.release = currentRelease;
  command.cutoff = currentFilterCutoff;
  command.resonance = currentFilterResonance;
  command.filterMode = currentFilterMode;
  queueSidCommand(command);
}

void printPanelDebugSummary(DebugEventSource source, const char* reason) {
  if (!kPanelDebug) {
    return;
  }
  if (runtimeMode == RuntimeMode::SerialSidCompat) {
    return;
  }

  sid_engine_monitor_t monitor = {};
  withSidLock([&]() { sid_engine_get_monitor(&monitor); });
  const auto& switches = ControlSurface::switches();

  Serial.printf(
      "%s -reason=%s-\n"
      "      run=%s perf=%u arp=%u env=%u model=%s split=%s vol=%.2f\n"
      "      wave=%s pw=%u det=%.2f glide=%.1f\n"
      "      adsr=%u/%u/%u/%u filt=%s %u/%u\n",
      sourcePrefix(source),
      reason,
      runtimeModeName(),
      static_cast<unsigned>(currentPerformanceMode),
      static_cast<unsigned>(currentArpSwitchMode),
      static_cast<unsigned>(currentEnvelopeTarget),
      currentUse6581 ? "6581" : "8580",
      currentSplitStereo ? "on" : "off",
      currentMasterVolume,
      sidWaveName(currentWaveform),
      static_cast<unsigned>(currentPulseWidth),
      unisonDetuneCents,
      currentGlideMs,
      static_cast<unsigned>(currentAttack),
      static_cast<unsigned>(currentDecay),
      static_cast<unsigned>(currentSustain),
      static_cast<unsigned>(currentRelease),
      sidFilterName(currentFilterMode),
      static_cast<unsigned>(currentFilterCutoff),
      static_cast<unsigned>(currentFilterResonance));

  Serial.printf(
      "      sw sid=%s poly=%s arp=%s env=%s fx=%s lfo1=%s lfo2=%s\n",
      switches.sidChip,
      switches.polyphony,
      switches.arpeggiator,
      switches.envelope,
      switches.chorus,
      switches.lfo1,
      switches.lfo2);

  Serial.printf(
      "      mon v1=%u/%s e=%u v2=%u/%s e=%u v3=%u/%s e=%u\n",
      static_cast<unsigned>(monitor.voice_freq[0]),
      sidWaveName(monitor.voice_control[0]),
      static_cast<unsigned>(monitor.voice_envelope[0]),
      static_cast<unsigned>(monitor.voice_freq[1]),
      sidWaveName(monitor.voice_control[1]),
      static_cast<unsigned>(monitor.voice_envelope[1]),
      static_cast<unsigned>(monitor.voice_freq[2]),
      sidWaveName(monitor.voice_control[2]),
      static_cast<unsigned>(monitor.voice_envelope[2]));
}

int findNote(uint8_t note) {
  for (uint8_t i = 0; i < noteCount; ++i) {
    if (noteStack[i].note == note) {
      return i;
    }
  }
  return -1;
}

void removeNoteAt(uint8_t index) {
  if (index >= noteCount) {
    return;
  }
  for (uint8_t i = index; i + 1 < noteCount; ++i) {
    noteStack[i] = noteStack[i + 1];
  }
  --noteCount;
}

int findArpNote(uint8_t note) {
  for (uint8_t i = 0; i < arpNotePoolCount; ++i) {
    if (arpNotePool[i].note == note) {
      return i;
    }
  }
  return -1;
}

void removeArpNoteAt(uint8_t index) {
  if (index >= arpNotePoolCount) {
    return;
  }
  for (uint8_t i = index; i + 1 < arpNotePoolCount; ++i) {
    arpNotePool[i] = arpNotePool[i + 1];
  }
  --arpNotePoolCount;
}

void clearArpNotePool() {
  arpNotePoolCount = 0;
}

void addOrUpdateArpNote(uint8_t note, uint8_t velocity, bool pressed) {
  const int existing = findArpNote(note);
  if (existing >= 0) {
    auto& entry = arpNotePool[existing];
    entry.velocity = velocity;
    entry.pressed = pressed;
    entry.order = ++arpOrderCounter;
    return;
  }

  if (arpNotePoolCount >= kNoteStackSize) {
    removeArpNoteAt(0);
  }

  arpNotePool[arpNotePoolCount].note = note;
  arpNotePool[arpNotePoolCount].velocity = velocity;
  arpNotePool[arpNotePoolCount].pressed = pressed;
  arpNotePool[arpNotePoolCount].order = ++arpOrderCounter;
  ++arpNotePoolCount;
}

void seedArpPoolFromPressedNotes() {
  clearArpNotePool();
  for (uint8_t i = 0; i < noteCount; ++i) {
    addOrUpdateArpNote(noteStack[i].note, noteStack[i].velocity, true);
  }
}

bool arpUsesLatchedPool() {
  return currentPerformanceMode == PerformanceMode::Arp &&
         currentArpSwitchMode != ArpSwitchMode::Single;
}

uint8_t buildArpSequence() {
  uint8_t ascending[kNoteStackSize];
  uint8_t ascendingCount = 0;
  for (uint8_t i = 0; i < arpNotePoolCount; ++i) {
    const uint8_t note = arpNotePool[i].note;
    bool duplicate = false;
    for (uint8_t j = 0; j < ascendingCount; ++j) {
      if (ascending[j] == note) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate && ascendingCount < kNoteStackSize) {
      ascending[ascendingCount++] = note;
    }
  }

  for (uint8_t i = 0; i < ascendingCount; ++i) {
    for (uint8_t j = i + 1; j < ascendingCount; ++j) {
      if (ascending[j] < ascending[i]) {
        const uint8_t tmp = ascending[i];
        ascending[i] = ascending[j];
        ascending[j] = tmp;
      }
    }
  }

  ArpNoteState ordered[kNoteStackSize];
  uint8_t orderedCount = 0;
  for (uint8_t i = 0; i < arpNotePoolCount; ++i) {
    ordered[orderedCount++] = arpNotePool[i];
  }
  for (uint8_t i = 0; i < orderedCount; ++i) {
    for (uint8_t j = i + 1; j < orderedCount; ++j) {
      if (ordered[j].order < ordered[i].order) {
        const ArpNoteState tmp = ordered[i];
        ordered[i] = ordered[j];
        ordered[j] = tmp;
      }
    }
  }

  uint8_t asPlayed[kNoteStackSize];
  uint8_t asPlayedCount = 0;
  for (uint8_t i = 0; i < orderedCount; ++i) {
    bool duplicate = false;
    for (uint8_t j = 0; j < asPlayedCount; ++j) {
      if (asPlayed[j] == ordered[i].note) {
        duplicate = true;
        break;
      }
    }
    if (!duplicate && asPlayedCount < kNoteStackSize) {
      asPlayed[asPlayedCount++] = ordered[i].note;
    }
  }

  uint8_t sequenceCount = 0;
  auto appendBaseUp = [&](const uint8_t* baseNotes, uint8_t baseCount) {
    for (uint8_t octave = 0; octave < currentArpRangeOctaves; ++octave) {
      for (uint8_t i = 0; i < baseCount; ++i) {
        const int note = static_cast<int>(baseNotes[i]) + (12 * octave);
        if (note >= 0 && note <= 127 && sequenceCount < sizeof(arpSequence)) {
          arpSequence[sequenceCount++] = static_cast<uint8_t>(note);
        }
      }
    }
  };
  auto appendBaseDown = [&](const uint8_t* baseNotes, uint8_t baseCount) {
    for (int octave = currentArpRangeOctaves - 1; octave >= 0; --octave) {
      for (int i = baseCount - 1; i >= 0; --i) {
        const int note = static_cast<int>(baseNotes[i]) + (12 * octave);
        if (note >= 0 && note <= 127 && sequenceCount < sizeof(arpSequence)) {
          arpSequence[sequenceCount++] = static_cast<uint8_t>(note);
        }
      }
    }
  };

  switch (currentArpPattern) {
    case ArpPattern::Up:
      appendBaseUp(ascending, ascendingCount);
      break;
    case ArpPattern::Down:
      appendBaseDown(ascending, ascendingCount);
      break;
    case ArpPattern::UpDown:
      appendBaseUp(ascending, ascendingCount);
      appendBaseDown(ascending, ascendingCount);
      break;
    case ArpPattern::DownUp:
      appendBaseDown(ascending, ascendingCount);
      appendBaseUp(ascending, ascendingCount);
      break;
    case ArpPattern::UpDownExclusive: {
      appendBaseUp(ascending, ascendingCount);
      uint8_t downTemp[kNoteStackSize * 4];
      uint8_t downTempCount = 0;
      for (int octave = currentArpRangeOctaves - 1; octave >= 0; --octave) {
        for (int i = ascendingCount - 1; i >= 0; --i) {
          const int note = static_cast<int>(ascending[i]) + (12 * octave);
          if (note >= 0 && note <= 127 && downTempCount < sizeof(downTemp)) {
            downTemp[downTempCount++] = static_cast<uint8_t>(note);
          }
        }
      }
      for (uint8_t i = 1; i + 1 < downTempCount && sequenceCount < sizeof(arpSequence); ++i) {
        arpSequence[sequenceCount++] = downTemp[i];
      }
      break;
    }
    case ArpPattern::AsPlayed:
      appendBaseUp(asPlayed, asPlayedCount);
      break;
    case ArpPattern::AsPlayedReverse: {
      uint8_t reverse[kNoteStackSize];
      for (uint8_t i = 0; i < asPlayedCount; ++i) {
        reverse[i] = asPlayed[asPlayedCount - 1 - i];
      }
      appendBaseUp(reverse, asPlayedCount);
      break;
    }
    case ArpPattern::Random:
    default:
      appendBaseUp(ascending, ascendingCount);
      break;
  }

  return sequenceCount;
}

void triggerPanelLfos(bool resetAllStartTimes, bool resetSyncPhase) {
  const uint32_t now = micros();
  for (auto& lfo : panelLfos) {
    if (resetAllStartTimes || lfo.triggerMicros == 0) {
      lfo.triggerMicros = now;
    }
    if (lfo.lastUpdateMicros == 0 || resetAllStartTimes) {
      lfo.lastUpdateMicros = now;
    }
    if (resetSyncPhase && lfo.mode == LfoSwitchMode::Sync) {
      lfo.phase = 0.0f;
      lfo.currentValue = 0.0f;
      lfo.lastUpdateMicros = now;
      lfo.triggerMicros = now;
    }
  }
}

float computeLfoContribution(uint8_t index, uint32_t nowMicros) {
  if (index >= 2) {
    return 0.0f;
  }
  PanelLfo& lfo = panelLfos[index];
  if (lfo.mode == LfoSwitchMode::Off || lfo.depth <= 0.0f) {
    lfo.currentValue = 0.0f;
    return 0.0f;
  }

  if (lfo.lastUpdateMicros == 0) {
    lfo.lastUpdateMicros = nowMicros;
  }
  float deltaTime = static_cast<float>(nowMicros - lfo.lastUpdateMicros) / 1000000.0f;
  lfo.lastUpdateMicros = nowMicros;
  lfo.phase += lfo.rateHz * deltaTime;
  bool wrapped = false;
  if (lfo.phase >= 1.0f) {
    lfo.phase -= floorf(lfo.phase);
    wrapped = true;
  }

  float value = 0.0f;
  switch (lfo.waveform) {
    case LfoWaveform::Triangle:
      value = 4.0f * fabsf(lfo.phase - 0.5f) - 1.0f;
      break;
    case LfoWaveform::SawForward:
      value = 2.0f * lfo.phase - 1.0f;
      break;
    case LfoWaveform::SawReverse:
      value = 1.0f - 2.0f * lfo.phase;
      break;
    case LfoWaveform::Square:
      value = lfo.phase < 0.5f ? 1.0f : -1.0f;
      break;
    case LfoWaveform::Random:
    default:
      if (wrapped) {
        lfo.lastRandomValue = static_cast<float>(random(-10000, 10001)) / 10000.0f;
      }
      value = lfo.lastRandomValue;
      break;
  }

  float fade = 1.0f;
  if (lfo.delaySeconds > 0.0f) {
    const uint32_t delayMicros = static_cast<uint32_t>(lfo.delaySeconds * 1000000.0f);
    const uint32_t elapsed = nowMicros - lfo.triggerMicros;
    fade = elapsed >= delayMicros ? 1.0f
                                  : static_cast<float>(elapsed) / static_cast<float>(delayMicros);
  }

  lfo.currentValue = value * lfo.depth * fade;
  return lfo.currentValue;
}

void updatePanelLfos() {
  const uint32_t nowMicros = micros();
  for (uint8_t i = 0; i < 2; ++i) {
    currentLfoContrib[i] = computeLfoContribution(i, nowMicros);
  }
}

float combinedLfoForTarget(LfoTarget target) {
  float total = 0.0f;
  for (uint8_t i = 0; i < 2; ++i) {
    if (panelLfos[i].target == target) {
      total += currentLfoContrib[i];
    }
  }
  if (total > 1.0f) total = 1.0f;
  if (total < -1.0f) total = -1.0f;
  return total;
}

float mapEnvAttackMs() {
  const float norm = static_cast<float>(ControlSurface::pot(ControlSurface::PotId::EnvAttack).out & 0x0F) / 15.0f;
  return 2.0f + (powf(norm, 2.1f) * 1800.0f);
}

float mapEnvDecayMs() {
  const float norm = static_cast<float>(ControlSurface::pot(ControlSurface::PotId::EnvDecay).out & 0x0F) / 15.0f;
  return 10.0f + (powf(norm, 1.9f) * 2400.0f);
}

float mapEnvSustain() {
  return static_cast<float>(ControlSurface::pot(ControlSurface::PotId::EnvSustain).out & 0x0F) / 15.0f;
}

float mapEnvReleaseMs() {
  const float norm = static_cast<float>(currentRelease & 0x0F) / 15.0f;
  return 12.0f + (powf(norm, 1.9f) * 3200.0f);
}

void updateModEnvelope() {
  const float attack = mapEnvAttackMs() * 0.001f;
  const float decay = mapEnvDecayMs() * 0.001f;
  const float sustain = mapEnvSustain();
  const float release = mapEnvReleaseMs() * 0.001f;
  const uint32_t now = micros();
  if (modEnvelope.lastUpdateMicros == 0) {
    modEnvelope.lastUpdateMicros = now;
  }
  float dt = static_cast<float>(now - modEnvelope.lastUpdateMicros) / 1000000.0f;
  modEnvelope.lastUpdateMicros = now;
  if (dt > 0.1f) dt = 0.1f;

  switch (modEnvelope.stage) {
    case ModEnvelope::Stage::Idle:
      modEnvelope.level = 0.0f;
      break;
    case ModEnvelope::Stage::Attack:
      if (attack > 0.001f) {
        modEnvelope.level += dt / attack;
        if (modEnvelope.level >= 1.0f) {
          modEnvelope.level = 1.0f;
          modEnvelope.stage = ModEnvelope::Stage::Decay;
        }
      } else {
        modEnvelope.level = 1.0f;
        modEnvelope.stage = ModEnvelope::Stage::Decay;
      }
      break;
    case ModEnvelope::Stage::Decay:
      if (decay > 0.001f) {
        modEnvelope.level -= dt / decay * (1.0f - sustain);
        if (modEnvelope.level <= sustain) {
          modEnvelope.level = sustain;
          modEnvelope.stage = ModEnvelope::Stage::Sustain;
        }
      } else {
        modEnvelope.level = sustain;
        modEnvelope.stage = ModEnvelope::Stage::Sustain;
      }
      break;
    case ModEnvelope::Stage::Sustain:
      modEnvelope.level = sustain;
      break;
    case ModEnvelope::Stage::Release:
      if (release > 0.001f) {
        modEnvelope.level -= dt / release * fmaxf(modEnvelope.level, sustain);
        if (modEnvelope.level <= 0.0f) {
          modEnvelope.level = 0.0f;
          modEnvelope.stage = ModEnvelope::Stage::Idle;
        }
      } else {
        modEnvelope.level = 0.0f;
        modEnvelope.stage = ModEnvelope::Stage::Idle;
      }
      break;
  }

  switch (currentEnvelopeTarget) {
    case EnvelopeTarget::Pitch:
      currentEnvPitchCents = modEnvelope.level * kPitchEnvMaxCents;
      currentEnvFilterNorm = 0.0f;
      break;
    case EnvelopeTarget::Filter:
      currentEnvPitchCents = 0.0f;
      currentEnvFilterNorm = modEnvelope.level * kFilterEnvMaxNorm;
      break;
    case EnvelopeTarget::Off:
    default:
      currentEnvPitchCents = 0.0f;
      currentEnvFilterNorm = 0.0f;
      break;
  }
}

void applyLfoSettingsFromPanel(uint8_t index) {
  if (index >= 2) {
    return;
  }
  PanelLfo& lfo = panelLfos[index];
  const auto speedId = index == 0 ? ControlSurface::PotId::Lfo1Speed : ControlSurface::PotId::Lfo2Speed;
  const auto delayId = index == 0 ? ControlSurface::PotId::Lfo1Delay : ControlSurface::PotId::Lfo2Delay;
  const auto depthId = index == 0 ? ControlSurface::PotId::Lfo1Depth : ControlSurface::PotId::Lfo2Depth;
  const auto waveId = index == 0 ? ControlSurface::PotId::Lfo1Wave : ControlSurface::PotId::Lfo2Wave;
  const auto targetId = index == 0 ? ControlSurface::PotId::Lfo1Target : ControlSurface::PotId::Lfo2Target;
  lfo.rateHz = mapLfoRateFromPot(ControlSurface::pot(speedId).out);
  lfo.delaySeconds = mapLfoDelayFromPot(ControlSurface::pot(delayId).out);
  lfo.depth = mapLfoDepthFromPot(ControlSurface::pot(depthId).out);
  lfo.waveform = decodeLfoWaveformValue(ControlSurface::pot(waveId).out);
  lfo.target = decodeLfoTarget(ControlSurface::pot(targetId).out);
}

void silenceVoice(uint8_t slot) {
  if (slot >= kLiveVoiceCount) {
    return;
  }
  SidCommand command = {};
  command.type = SidCommandType::SilenceVoice;
  command.voice = slot;
  queueSidCommand(command);
  voices[slot] = {};
}

void releaseVoice(uint8_t slot) {
  if (slot >= kLiveVoiceCount || !voices[slot].assigned) {
    return;
  }
  SidCommand command = {};
  command.type = SidCommandType::ReleaseVoice;
  command.voice = slot;
  queueSidCommand(command);
  voices[slot].assigned = false;
  voices[slot].held = false;
  voices[slot].note = kNoMidiNote;
}

void triggerVoice(uint8_t slot, uint8_t note, uint8_t velocity, float initialHz) {
  if (slot >= kLiveVoiceCount || note == kNoMidiNote) {
    return;
  }
  SidCommand command = {};
  command.type = SidCommandType::TriggerVoice;
  command.voice = slot;
  command.note = note;
  command.velocity = velocity == 0 ? 100 : velocity;
  command.frequencyHz = initialHz;
  queueSidCommand(command);
  voices[slot].note = note;
  voices[slot].velocity = velocity == 0 ? 100 : velocity;
  voices[slot].assigned = true;
  voices[slot].held = true;
  voices[slot].currentHz = initialHz;
  voices[slot].targetHz = initialHz;
}

void setVoiceTarget(uint8_t slot, uint8_t note, uint8_t velocity, float targetHz, bool retrigger) {
  if (slot >= kLiveVoiceCount) {
    return;
  }
  if (note == kNoMidiNote) {
    releaseVoice(slot);
    return;
  }

  VoiceRuntime& voice = voices[slot];
  const bool noteChanged = !voice.assigned || voice.note != note;
  const bool needTrigger = retrigger || !voice.assigned || (!voice.held) ||
                           !(currentGlideMs > 0.0f && noteChanged);
  if (needTrigger) {
    triggerVoice(slot, note, velocity, targetHz);
  } else {
    voice.note = note;
    voice.velocity = velocity == 0 ? 100 : velocity;
    voice.assigned = true;
    voice.held = true;
  }
  voice.targetHz = targetHz;
  if (currentGlideMs <= 0.0f || needTrigger) {
    voice.currentHz = targetHz;
    SidCommand command = {};
    command.type = SidCommandType::SetVoiceFrequency;
    command.voice = slot;
    command.frequencyHz = targetHz;
    queueSidCommand(command);
  }
}

void releaseAllVoices() {
  for (uint8_t i = 0; i < kLiveVoiceCount; ++i) {
    releaseVoice(i);
  }
}

void silenceAllVoices() {
  for (uint8_t i = 0; i < kLiveVoiceCount; ++i) {
    silenceVoice(i);
  }
}

void refreshVoiceTargets(bool retrigger = false) {
  if (runtimeMode != RuntimeMode::MidiPanel) {
    return;
  }

  updatePanelLfos();
  updateModEnvelope();

  int waveIndex = static_cast<int>(baseWaveIndex) +
                  static_cast<int>(roundf(combinedLfoForTarget(LfoTarget::Waveform) * 1.5f));
  if (waveIndex < 0) waveIndex = 0;
  if (waveIndex > 3) waveIndex = 3;
  currentWaveform = waveformFromIndex(waveIndex);

  float pulseWidthNorm = static_cast<float>(basePulseWidth) / 4095.0f;
  pulseWidthNorm += combinedLfoForTarget(LfoTarget::PulseWidth) * kPulseWidthLfoMaxNorm;
  pulseWidthNorm = clamp01(pulseWidthNorm);
  currentPulseWidth = static_cast<uint16_t>((pulseWidthNorm * 4095.0f) + 0.5f);

  float cutoffNorm = static_cast<float>(baseFilterCutoff) / 2047.0f;
  cutoffNorm += combinedLfoForTarget(LfoTarget::Cutoff) * kCutoffLfoMaxNorm;
  cutoffNorm += currentEnvFilterNorm;
  cutoffNorm = clamp01(cutoffNorm);
  currentFilterCutoff = static_cast<uint16_t>((cutoffNorm * 2047.0f) + 0.5f);
  currentFilterResonance = baseFilterResonance;
  syncSidPatch();

  const float pitchLfoCents = combinedLfoForTarget(LfoTarget::Pitch) * kPitchLfoMaxCents;
  const float detuneLfoCents = (currentPerformanceMode != PerformanceMode::Poly)
                                   ? combinedLfoForTarget(LfoTarget::Detune) * kDetuneLfoMaxCents
                                   : 0.0f;
  uint8_t immediateVoiceCount = 0;
  SidCommand immediateFrequencyCommands[kLiveVoiceCount];

  for (uint8_t voice = 0; voice < kLiveVoiceCount; ++voice) {
    if (!voices[voice].assigned || voices[voice].note == kNoMidiNote) {
      continue;
    }
    float cents = pitchLfoCents + currentEnvPitchCents;
    if (currentPerformanceMode == PerformanceMode::Unison ||
        currentPerformanceMode == PerformanceMode::Arp) {
      if (voice == 1) {
        if (unisonOctaveSpreadEnabled) {
          cents -= 1200.0f;
        }
        cents += unisonDetuneCents + detuneLfoCents;
      } else if (voice == 2) {
        if (unisonOctaveSpreadEnabled) {
          cents -= 2400.0f;
        }
        cents -= unisonDetuneCents + detuneLfoCents;
      }
    }
    voices[voice].targetHz = noteToHz(voices[voice].note, cents);
    if (!retrigger && currentGlideMs <= 0.0f) {
      voices[voice].currentHz = voices[voice].targetHz;
      immediateFrequencyCommands[immediateVoiceCount].type = SidCommandType::SetVoiceFrequency;
      immediateFrequencyCommands[immediateVoiceCount].voice = voice;
      immediateFrequencyCommands[immediateVoiceCount].frequencyHz = voices[voice].targetHz;
      ++immediateVoiceCount;
    }
  }

  syncSidPatch();
  for (uint8_t i = 0; i < immediateVoiceCount; ++i) {
    queueSidCommand(immediateFrequencyCommands[i]);
  }
}

void serviceVoiceGlide() {
  if (runtimeMode != RuntimeMode::MidiPanel) {
    return;
  }
  const uint32_t nowMs = millis();
  (void)nowMs;
  const float glideSeconds = currentGlideMs * 0.001f;
  const float stepMs = static_cast<float>(kModRefreshMs);
  bool anyVoiceUpdated = false;
  for (uint8_t voice = 0; voice < kLiveVoiceCount; ++voice) {
    if (!voices[voice].assigned || voices[voice].note == kNoMidiNote) {
      continue;
    }
    if (currentGlideMs <= 0.0f) {
      voices[voice].currentHz = voices[voice].targetHz;
      anyVoiceUpdated = true;
      continue;
    }
    float diff = voices[voice].targetHz - voices[voice].currentHz;
    if (fabsf(diff) < 0.01f) {
      voices[voice].currentHz = voices[voice].targetHz;
      continue;
    }
    float alpha = stepMs / (glideSeconds * 1000.0f);
    if (alpha < 0.001f) alpha = 0.001f;
    if (alpha > 1.0f) alpha = 1.0f;
    voices[voice].currentHz += diff * alpha;
    anyVoiceUpdated = true;
  }

  if (!anyVoiceUpdated) {
    return;
  }

  for (uint8_t voice = 0; voice < kLiveVoiceCount; ++voice) {
    if (!voices[voice].assigned || voices[voice].note == kNoMidiNote) {
      continue;
    }
    SidCommand command = {};
    command.type = SidCommandType::SetVoiceFrequency;
    command.voice = voice;
    command.frequencyHz = voices[voice].currentHz;
    queueSidCommand(command);
  }
}

uint32_t arpStepIntervalMs() {
  if (currentArpRateHz <= 0.0f) {
    return kDefaultArpStepMs;
  }
  const uint32_t interval = static_cast<uint32_t>((1000.0f / currentArpRateHz) + 0.5f);
  return interval == 0 ? 1 : interval;
}

void resetArpRuntime(bool resetIndex) {
  if (resetIndex) {
    arpStepIndex = 0;
  }
  arpSingleAwaitingStop = false;
  arpSingleStepsRemaining = 0;
  lastArpStepMs = millis();
}

void assignPolyVoices(bool retrigger) {
  const uint8_t activeCount = noteCount < kLiveVoiceCount ? noteCount : kLiveVoiceCount;
  const uint8_t startIndex = noteCount > kLiveVoiceCount ? noteCount - kLiveVoiceCount : 0;
  for (uint8_t voice = 0; voice < kLiveVoiceCount; ++voice) {
    if (voice < activeCount) {
      const NoteStackEntry& entry = noteStack[startIndex + voice];
      setVoiceTarget(voice, entry.note, entry.velocity, noteToHz(entry.note), retrigger);
    } else {
      releaseVoice(voice);
    }
  }
  refreshVoiceTargets(retrigger);
}

void assignUnisonVoices(bool retrigger) {
  if (noteCount == 0) {
    releaseAllVoices();
    return;
  }
  const NoteStackEntry& entry = noteStack[noteCount - 1];
  const float baseHz = noteToHz(entry.note);
  for (uint8_t voice = 0; voice < kLiveVoiceCount; ++voice) {
    setVoiceTarget(voice, entry.note, entry.velocity, baseHz, retrigger);
  }
  refreshVoiceTargets(retrigger);
}

void applyArpState(bool retrigger) {
  const uint8_t sequenceCount = buildArpSequence();
  if (sequenceCount == 0) {
    releaseAllVoices();
    resetArpRuntime(true);
    return;
  }

  if (arpStepIndex >= sequenceCount) {
    arpStepIndex = 0;
  }
  if (retrigger && currentArpSwitchMode == ArpSwitchMode::Single) {
    arpSingleStepsRemaining = sequenceCount;
    arpSingleAwaitingStop = false;
  }

  const uint8_t note =
      currentArpPattern == ArpPattern::Random ? arpSequence[random(sequenceCount)] : arpSequence[arpStepIndex];
  const uint8_t velocity =
      noteCount == 0 ? 100 : (noteStack[noteCount - 1].velocity == 0 ? 100 : noteStack[noteCount - 1].velocity);
  const float baseHz = noteToHz(note);
  for (uint8_t voice = 0; voice < kLiveVoiceCount; ++voice) {
    setVoiceTarget(voice, note, velocity, baseHz, retrigger);
  }
  refreshVoiceTargets(retrigger);
  lastArpStepMs = millis();
  if (currentArpSwitchMode == ArpSwitchMode::Single && arpSingleStepsRemaining > 0) {
    --arpSingleStepsRemaining;
    if (arpSingleStepsRemaining == 0) {
      arpSingleAwaitingStop = true;
    }
  }
}

void applyPerformanceState(bool retrigger) {
  switch (currentPerformanceMode) {
    case PerformanceMode::Unison:
      assignUnisonVoices(retrigger);
      break;
    case PerformanceMode::Arp:
      applyArpState(retrigger);
      break;
    case PerformanceMode::Poly:
      assignPolyVoices(retrigger);
      break;
  }
}

void serviceArp(uint32_t now) {
  if (runtimeMode != RuntimeMode::MidiPanel || currentPerformanceMode != PerformanceMode::Arp) {
    return;
  }
  const uint8_t sequenceCount = buildArpSequence();
  if (sequenceCount == 0) {
    return;
  }
  if (currentArpSwitchMode == ArpSwitchMode::Single &&
      arpSingleStepsRemaining == 0 &&
      !arpSingleAwaitingStop) {
    return;
  }
  const uint32_t intervalMs = arpStepIntervalMs();
  if (now - lastArpStepMs < intervalMs) {
    return;
  }
  if (arpSingleAwaitingStop) {
    releaseAllVoices();
    arpSingleAwaitingStop = false;
    return;
  }
  arpStepIndex = (arpStepIndex + 1) % sequenceCount;
  applyArpState(true);
}

void resetSerialQueue() {
  serialProbeCount = 0;
  serialQueueHead = 0;
  serialQueueTail = 0;
  serialQueueCount = 0;
  serialQueueDropped = 0;
  serialDelayCarryCycles = 0;
}

void discardPendingSerialInput() {
  serialProbeCount = 0;
  while (Serial.available() > 0) {
    if (Serial.read() < 0) {
      break;
    }
  }
}

void requestUsbReenumeration() {
#if defined(ARDUINO_ARCH_RP2040)
  usbReenumerationRequested = true;
#endif
}

void serviceUsbReenumeration() {
#if defined(ARDUINO_ARCH_RP2040)
  if (!usbReenumerationRequested) {
    return;
  }

  usbReenumerationRequested = false;
  Serial.flush();
  TinyUSBDevice.detach();
  delay(40);
  TinyUSBDevice.attach();
  delay(40);
#endif
}

void latchStereoControlsFromPanel(const ControlSurface::SwitchSnapshot& switches) {
  latchedStereoBlend = stereoBlendFromPot(ControlSurface::pot(ControlSurface::PotId::Reverb));
  latchedSplitStereo = strcmp(switches.chorus, "off") != 0;
  stereoControlsLatched = true;
}

void applySwitchAssignments(const ControlSurface::SwitchSnapshot& switches) {
  currentUse6581 = strcmp(switches.sidChip, "6581") == 0;
  if (runtimeMode == RuntimeMode::SerialSidCompat) {
    if (!stereoControlsLatched) {
      latchStereoControlsFromPanel(switches);
    }
    currentStereoBlend = latchedStereoBlend;
    currentSplitStereo = latchedSplitStereo;
  } else {
    currentStereoBlend = stereoBlendFromPot(ControlSurface::pot(ControlSurface::PotId::Reverb));
    currentSplitStereo = strcmp(switches.chorus, "off") != 0;
  }
  const PerformanceMode nextPerformanceMode = decodePerformanceMode(switches);
  const ArpSwitchMode nextArpSwitchMode = decodeArpSwitchMode(switches);
  const EnvelopeTarget nextEnvelopeTarget = decodeEnvelopeTarget(switches);
  const LfoSwitchMode nextLfo1Mode = decodeLfoMode(switches.lfo1);
  const LfoSwitchMode nextLfo2Mode = decodeLfoMode(switches.lfo2);

  const bool performanceChanged = nextPerformanceMode != currentPerformanceMode;
  currentPerformanceMode = nextPerformanceMode;
  currentArpSwitchMode = nextArpSwitchMode;
  currentEnvelopeTarget = nextEnvelopeTarget;
  panelLfos[0].mode = nextLfo1Mode;
  panelLfos[1].mode = nextLfo2Mode;

  syncSidGlobals();
  if (runtimeMode == RuntimeMode::MidiPanel) {
    if (performanceChanged && currentPerformanceMode == PerformanceMode::Arp) {
      seedArpPoolFromPressedNotes();
    }
    resetArpRuntime(true);
    refreshVoiceTargets(false);
    applyPerformanceState(true);
  }
}

void maybeRefreshSwitchState() {
  const auto& switches = ControlSurface::switches();
  if (!switches.available) {
    return;
  }
  if (switches.rawBits == lastSwitchBits) {
    return;
  }
  lastSwitchBits = switches.rawBits;
  applySwitchAssignments(switches);
  printPanelDebugSummary(DebugEventSource::ControlSurfaceMode, "switches");
}

void enterMidiPanelMode() {
  if (runtimeMode == RuntimeMode::MidiPanel) {
    return;
  }
  const bool shouldReenumerateUsb = serialSidSawCdcConnection;
  runtimeMode = RuntimeMode::MidiPanel;
  serialSidSawCdcConnection = false;
  serialSidLastCdcConnected = false;
  stereoControlsLatched = false;
  resetSerialQueue();
  withSidLock([&]() {
    sid_engine_reset_queue_state();
    sid_engine_all_notes_off();
  });
  silenceAllVoices();
  ControlSurface::rebasePots();
  lastSwitchBits = ControlSurface::switches().rawBits;
  applySwitchAssignments(ControlSurface::switches());
  if (shouldReenumerateUsb) {
    requestUsbReenumeration();
  }
  printPanelDebugSummary(DebugEventSource::ControlSurfaceMode, "return-midi");
}

void enterSerialSidCompatMode() {
  if (runtimeMode == RuntimeMode::SerialSidCompat) {
    return;
  }
  runtimeMode = RuntimeMode::SerialSidCompat;
  latchStereoControlsFromPanel(ControlSurface::switches());
  resetSerialQueue();
  withSidLock([&]() {
    sid_engine_reset_queue_state();
    sid_engine_all_notes_off();
  });
  silenceAllVoices();
  printPanelDebugSummary(DebugEventSource::ControlSurfaceMode, "serial-sid");
}

void queueSerialSidEvent(uint32_t deltaCycles, uint8_t addr, uint8_t value, uint32_t now) {
  if (!(addr <= 0x18u || addr == kSidDelayAddr)) {
    return;
  }

  uint32_t totalDelta = deltaCycles;

  enterSerialSidCompatMode();
  lastSerialSidRxMs = now;
  noteMidiActivity();

  if (addr == kSidDelayAddr) {
    const uint64_t carried = static_cast<uint64_t>(serialDelayCarryCycles) +
                             static_cast<uint64_t>(deltaCycles);
    serialDelayCarryCycles =
        carried > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(carried);
    return;
  }

  if (serialDelayCarryCycles != 0) {
    const uint64_t carried = static_cast<uint64_t>(serialDelayCarryCycles) +
                             static_cast<uint64_t>(deltaCycles);
    totalDelta = carried > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(carried);
    serialDelayCarryCycles = 0;
  }

  if (serialQueueCount >= kSerialQueueCapacity) {
    serialQueueHead = (serialQueueHead + 1u) % kSerialQueueCapacity;
    --serialQueueCount;
    ++serialQueueDropped;
  }

  serialQueue[serialQueueTail].deltaCycles = totalDelta;
  serialQueue[serialQueueTail].addr = addr;
  serialQueue[serialQueueTail].value = value;
  serialQueueTail = (serialQueueTail + 1u) % kSerialQueueCapacity;
  ++serialQueueCount;
}

bool popSerialSidEvent(SerialSidEvent& event) {
  if (serialQueueCount == 0) {
    return false;
  }
  event = serialQueue[serialQueueHead];
  serialQueueHead = (serialQueueHead + 1u) % kSerialQueueCapacity;
  --serialQueueCount;
  return true;
}

void processSerialSidStream(uint32_t now) {
  size_t bytesRead = 0;
  size_t eventsQueued = 0;
  while (Serial.available() > 0 &&
         bytesRead < kMaxSerialBytesPerLoop &&
         eventsQueued < kMaxSerialQueueEventsPerLoop) {
    const int nextByte = Serial.read();
    if (nextByte < 0) {
      break;
    }

    serialProbeBuffer[serialProbeCount++] = static_cast<uint8_t>(nextByte);
    ++bytesRead;
    if (serialProbeCount < kSerialTimedEventSize) {
      continue;
    }

    const uint32_t deltaCycles =
        static_cast<uint32_t>(serialProbeBuffer[0]) |
        (static_cast<uint32_t>(serialProbeBuffer[1]) << 8);
    queueSerialSidEvent(deltaCycles, serialProbeBuffer[2], serialProbeBuffer[3], now);
    serialProbeCount = 0;
    ++eventsQueued;
  }
}

bool serialSidCdcConnected() {
#if defined(ARDUINO_ARCH_RP2040)
  const bool connected = static_cast<bool>(Serial) || Serial.dtr();
  if (connected) {
    serialSidSawCdcConnection = true;
  }
  return connected;
#else
  return true;
#endif
}

bool serialSidTransportIdle() {
  if (serialProbeCount != 0 || serialQueueCount != 0 || Serial.available() > 0) {
    return false;
  }
  return withSidLockResult([&]() { return sid_engine_get_queue_depth(); }) == 0;
}

void serviceSerialSidPlayback() {
  if (runtimeMode != RuntimeMode::SerialSidCompat) {
    return;
  }

  size_t eventsQueued = 0;
  while (serialQueueCount > 0 && eventsQueued < kMaxSidEngineEventsPerLoop) {
    const uint32_t depth = withSidLockResult([&]() { return sid_engine_get_queue_depth(); });
    if (depth > kSidEngineQueueHighWater) {
      break;
    }

    SerialSidEvent event;
    if (!popSerialSidEvent(event)) {
      break;
    }
    if (event.addr == kSidDelayAddr) {
      const uint64_t carried = static_cast<uint64_t>(serialDelayCarryCycles) +
                               static_cast<uint64_t>(event.deltaCycles);
      serialDelayCarryCycles =
          carried > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(carried);
      continue;
    }

    uint32_t totalDelta = event.deltaCycles;
    if (serialDelayCarryCycles != 0) {
      const uint64_t carried = static_cast<uint64_t>(serialDelayCarryCycles) +
                               static_cast<uint64_t>(event.deltaCycles);
      totalDelta = carried > 0xFFFFFFFFull ? 0xFFFFFFFFu : static_cast<uint32_t>(carried);
      serialDelayCarryCycles = 0;
    }

    withSidLock([&]() {
      sid_engine_queue_event(
          kSidSerialChipMask,
          static_cast<uint8_t>(event.addr & 0x1Fu),
          event.value,
          totalDelta);
    });
    ++eventsQueued;
  }
}

void applyPotAssignment(ControlSurface::PotId id, const ControlSurface::PotReading& reading) {
  switch (id) {
    case ControlSurface::PotId::WavePreset:
      baseWaveIndex = waveIndexFromPot(reading);
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::PulseWidth:
      basePulseWidth = reading.out;
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::Detune: {
      const uint16_t octaveSpreadMin =
          kDetuneOctaveSpreadCenter > kDetuneOctaveSpreadDeadband
              ? static_cast<uint16_t>(kDetuneOctaveSpreadCenter - kDetuneOctaveSpreadDeadband)
              : 0;
      const uint16_t octaveSpreadMax =
          static_cast<uint16_t>(
              min<uint32_t>(4095U, static_cast<uint32_t>(kDetuneOctaveSpreadCenter + kDetuneOctaveSpreadDeadband)));

      if (reading.out <= kDetuneOffThreshold) {
        unisonDetuneCents = 0.0f;
        unisonOctaveSpreadEnabled = false;
      } else if (reading.out < octaveSpreadMin) {
        const float span = static_cast<float>(octaveSpreadMin - kDetuneOffThreshold);
        const float norm = span > 0.0f
                               ? static_cast<float>(reading.out - kDetuneOffThreshold) / span
                               : 0.0f;
        unisonDetuneCents = norm * kMaxUnisonDetuneCents;
        unisonOctaveSpreadEnabled = false;
      } else if (reading.out <= octaveSpreadMax) {
        unisonDetuneCents = 0.0f;
        unisonOctaveSpreadEnabled = true;
      } else {
        const float span = static_cast<float>(4095U - octaveSpreadMax);
        const float norm = span > 0.0f
                               ? static_cast<float>(reading.out - octaveSpreadMax) / span
                               : 0.0f;
        unisonDetuneCents = norm * kMaxUnisonDetuneCents;
        unisonOctaveSpreadEnabled = true;
      }
      refreshVoiceTargets(false);
      break;
    }
    case ControlSurface::PotId::Volume:
      currentMasterVolume = masterVolumeFromPanel();
      syncSidGlobals();
      break;
    case ControlSurface::PotId::Cutoff:
      baseFilterCutoff = reading.out > 2047u ? 2047u : reading.out;
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::Resonance:
      baseFilterResonance = reading.out & 0x0Fu;
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::FilterType:
      currentFilterMode = reading.out & 0x07u;
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::Glide:
      currentGlideMs = ControlSurface::glideMs();
      break;
    case ControlSurface::PotId::Reverb:
      currentStereoBlend = stereoBlendFromPot(reading);
      syncSidGlobals();
      break;
    case ControlSurface::PotId::VcaAttack:
      currentAttack = reading.out & 0x0Fu;
      syncSidPatch();
      break;
    case ControlSurface::PotId::VcaDecay:
      currentDecay = reading.out & 0x0Fu;
      syncSidPatch();
      break;
    case ControlSurface::PotId::VcaSustain:
      currentSustain = reading.out & 0x0Fu;
      syncSidPatch();
      break;
    case ControlSurface::PotId::VcaRelease:
      currentRelease = reading.out & 0x0Fu;
      syncSidPatch();
      break;
    case ControlSurface::PotId::EnvAttack:
    case ControlSurface::PotId::EnvDecay:
    case ControlSurface::PotId::EnvSustain:
      updateModEnvelope();
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::ArpSpeed:
      currentArpRateHz = mapArpRateFromPot(reading.out);
      currentArpSyncSubdivision = mapArpSubdivisionIndexFromPot(reading.out);
      currentArpSyncPulses = kArpSyncDivisions[currentArpSyncSubdivision].pulses;
      break;
    case ControlSurface::PotId::ArpRange:
      currentArpRangeOctaves = mapArpRangeOctavesFromPot(reading.out);
      if (currentPerformanceMode == PerformanceMode::Arp) {
        applyPerformanceState(true);
      }
      break;
    case ControlSurface::PotId::ArpType:
      currentArpPattern = decodeArpPatternFromPot(reading.out);
      arpStepIndex = 0;
      if (currentPerformanceMode == PerformanceMode::Arp) {
        applyPerformanceState(true);
      }
      break;
    case ControlSurface::PotId::Lfo1Speed:
    case ControlSurface::PotId::Lfo1Delay:
    case ControlSurface::PotId::Lfo1Depth:
    case ControlSurface::PotId::Lfo1Wave:
    case ControlSurface::PotId::Lfo1Target:
      applyLfoSettingsFromPanel(0);
      refreshVoiceTargets(false);
      break;
    case ControlSurface::PotId::Lfo2Speed:
    case ControlSurface::PotId::Lfo2Delay:
    case ControlSurface::PotId::Lfo2Depth:
    case ControlSurface::PotId::Lfo2Wave:
    case ControlSurface::PotId::Lfo2Target:
      applyLfoSettingsFromPanel(1);
      refreshVoiceTargets(false);
      break;
    default:
      break;
  }
}

void applyCurrentPanelState() {
  baseWaveIndex = waveIndexFromPot(ControlSurface::pot(ControlSurface::PotId::WavePreset));
  basePulseWidth = ControlSurface::pot(ControlSurface::PotId::PulseWidth).out;
  currentAttack = ControlSurface::pot(ControlSurface::PotId::VcaAttack).out & 0x0Fu;
  currentDecay = ControlSurface::pot(ControlSurface::PotId::VcaDecay).out & 0x0Fu;
  currentSustain = ControlSurface::pot(ControlSurface::PotId::VcaSustain).out & 0x0Fu;
  currentRelease = ControlSurface::pot(ControlSurface::PotId::VcaRelease).out & 0x0Fu;
  baseFilterCutoff = ControlSurface::pot(ControlSurface::PotId::Cutoff).out > 2047u
                         ? 2047u
                         : ControlSurface::pot(ControlSurface::PotId::Cutoff).out;
  baseFilterResonance = ControlSurface::pot(ControlSurface::PotId::Resonance).out & 0x0Fu;
  currentFilterMode = ControlSurface::pot(ControlSurface::PotId::FilterType).out & 0x07u;
  currentMasterVolume = masterVolumeFromPanel();
  currentStereoBlend = stereoBlendFromPot(ControlSurface::pot(ControlSurface::PotId::Reverb));
  currentGlideMs = ControlSurface::glideMs();
  applyLfoSettingsFromPanel(0);
  applyLfoSettingsFromPanel(1);
  applyPotAssignment(ControlSurface::PotId::Detune, ControlSurface::pot(ControlSurface::PotId::Detune));
  currentArpRateHz = mapArpRateFromPot(ControlSurface::pot(ControlSurface::PotId::ArpSpeed).out);
  currentArpSyncSubdivision = mapArpSubdivisionIndexFromPot(ControlSurface::pot(ControlSurface::PotId::ArpSpeed).out);
  currentArpSyncPulses = kArpSyncDivisions[currentArpSyncSubdivision].pulses;
  currentArpRangeOctaves = mapArpRangeOctavesFromPot(ControlSurface::pot(ControlSurface::PotId::ArpRange).out);
  currentArpPattern = decodeArpPatternFromPot(ControlSurface::pot(ControlSurface::PotId::ArpType).out);

  const auto& switches = ControlSurface::switches();
  latchedStereoBlend = currentStereoBlend;
  latchedSplitStereo = strcmp(switches.chorus, "off") != 0;
  stereoControlsLatched = false;
  currentUse6581 = strcmp(switches.sidChip, "6581") == 0;
  currentSplitStereo = latchedSplitStereo;
  currentPerformanceMode = decodePerformanceMode(switches);
  currentArpSwitchMode = decodeArpSwitchMode(switches);
  currentEnvelopeTarget = decodeEnvelopeTarget(switches);
  panelLfos[0].mode = decodeLfoMode(switches.lfo1);
  panelLfos[1].mode = decodeLfoMode(switches.lfo2);

  syncSidGlobals();
  refreshVoiceTargets(false);
}

bool setupRpAudio() {
#if defined(ARDUINO_ARCH_RP2040)
  rpAudioOut.setSysClk(kAudioSampleRate);
  rpAudioOut.setBCLK(PIN_LCK_AUDIO_BOARD);
  rpAudioOut.swapClocks();
  rpAudioOut.setDATA(PIN_DIN_AUDIO_BOARD);
  rpAudioOut.setMCLK(PIN_SCK_AUDIO_BOARD);
  rpAudioOut.setMCLKmult(256);
  rpAudioOut.setBitsPerSample(16);
  rpAudioOut.setBuffers(kAudioBufferCount, kAudioBufferWords);
  rpAudioReady = rpAudioOut.begin(kAudioSampleRate);
  return rpAudioReady;
#else
  return true;
#endif
}

void serviceRpAudio() {
#if defined(ARDUINO_ARCH_RP2040)
  if (!rpAudioReady) {
    return;
  }

  withSidLock([&]() { serviceQueuedSidCommands(); });

  const int available = rpAudioOut.availableForWrite();
  if (available < 4) {
    return;
  }

  size_t frames = static_cast<size_t>(available / 4);
  if (frames > kAudioFramesPerService) {
    frames = kAudioFramesPerService;
  }
  if (frames > kAudioRenderBatchFrames) {
    frames = kAudioRenderBatchFrames;
  }

  int16_t leftFrames[kAudioRenderBatchFrames];
  int16_t rightFrames[kAudioRenderBatchFrames];
  withSidLock([&]() {
    serviceQueuedSidCommands();
    for (size_t i = 0; i < frames; ++i) {
      sid_engine_render_frame(&leftFrames[i], &rightFrames[i]);
    }
  });

  for (size_t i = 0; i < frames; ++i) {
    rpAudioOut.write16(leftFrames[i], rightFrames[i]);
  }
#endif
}

void handleNoteOn(byte channel, byte note, byte velocity);
void handleNoteOff(byte channel, byte note, byte velocity);
void handleControlChange(byte channel, byte control, byte value);

void setupUsbMidiTransport() {
#if defined(ARDUINO_ARCH_RP2040)
  usbMidiDevice.begin();
  panelUsbMidi.begin(MIDI_CHANNEL_OMNI);
  panelUsbMidi.turnThruOff();
  panelUsbMidi.setHandleNoteOn(handleNoteOn);
  panelUsbMidi.setHandleNoteOff(handleNoteOff);
  panelUsbMidi.setHandleControlChange(handleControlChange);
#endif
}

void serviceUsbMidiTransport() {
#if defined(ARDUINO_ARCH_RP2040)
  while (panelUsbMidi.read()) {
  }
#endif
}

void handleNoteOn(byte channel, byte note, byte velocity) {
  (void)channel;
  if (runtimeMode != RuntimeMode::MidiPanel) {
    noteMidiActivity();
    return;
  }

  if (velocity == 0) {
    handleNoteOff(channel, note, velocity);
    return;
  }

  const int existing = findNote(note);
  if (existing >= 0) {
    removeNoteAt(static_cast<uint8_t>(existing));
  }
  if (noteCount < kNoteStackSize) {
    noteStack[noteCount++] = {note, velocity};
  } else {
    removeNoteAt(0);
    noteStack[noteCount++] = {note, velocity};
  }

  if (currentPerformanceMode == PerformanceMode::Arp) {
    const bool latchedArp = arpUsesLatchedPool();
    const bool wasIdle = arpNotePoolCount == 0;
    seedArpPoolFromPressedNotes();
    if (latchedArp && !wasIdle) {
      applyArpState(false);
      printPanelDebugSummary(DebugEventSource::Midi, "note-on");
      noteMidiActivity();
      return;
    }
  }

  triggerPanelLfos(false, true);
  modEnvelope.stage = ModEnvelope::Stage::Attack;
  modEnvelope.level = 0.0f;
  modEnvelope.lastUpdateMicros = micros();
  if (currentPerformanceMode == PerformanceMode::Arp) {
    resetArpRuntime(true);
  }
  applyPerformanceState(true);
  printPanelDebugSummary(DebugEventSource::Midi, "note-on");
  noteMidiActivity();
}

void handleNoteOff(byte channel, byte note, byte velocity) {
  (void)channel;
  (void)velocity;
  if (runtimeMode != RuntimeMode::MidiPanel) {
    noteMidiActivity();
    return;
  }

  const int existing = findNote(note);
  if (existing >= 0) {
    removeNoteAt(static_cast<uint8_t>(existing));
  }

  if (currentPerformanceMode == PerformanceMode::Arp) {
    if (arpUsesLatchedPool()) {
      printPanelDebugSummary(DebugEventSource::Midi, "note-off");
      noteMidiActivity();
      return;
    }
    seedArpPoolFromPressedNotes();
    resetArpRuntime(true);
  }

  if (noteCount == 0) {
    modEnvelope.stage = ModEnvelope::Stage::Release;
    modEnvelope.lastUpdateMicros = micros();
  }

  applyPerformanceState(true);
  printPanelDebugSummary(DebugEventSource::Midi, "note-off");
  noteMidiActivity();
}

void handleControlChange(byte channel, byte control, byte value) {
  (void)channel;
  (void)value;
  if (control == 120 || control == 123) {
    noteCount = 0;
    clearArpNotePool();
    resetArpRuntime(true);
    modEnvelope.stage = ModEnvelope::Stage::Idle;
    releaseAllVoices();
    printPanelDebugSummary(DebugEventSource::Midi, "all-notes-off");
  }
  noteMidiActivity();
}

}  // namespace

void setup() {
  Serial.begin(kSerialBaud);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

#if defined(ARDUINO_ARCH_RP2040)
  mutex_init(&sidMutex);
  mutex_init(&sidCommandMutex);
#endif

  withSidLock([&]() {
    sid_engine_init(kAudioSampleRate);
    sid_engine_set_soft_clip(true);
    sid_engine_set_soft_clip_knee(22000.0f);
    sid_engine_set_highpass_coeff(0.995f);
  });

  setupUsbMidiTransport();

  ControlSurface::begin();
  ControlSurface::rebasePots();
  for (auto& lfo : panelLfos) {
    lfo.triggerMicros = micros();
    lfo.lastUpdateMicros = lfo.triggerMicros;
  }
  applyCurrentPanelState();
  lastSwitchBits = ControlSurface::switches().rawBits;

#if defined(ARDUINO_ARCH_RP2040)
  rpAudioCoreStartRequested = true;
  const uint32_t audioWaitStartMs = millis();
  while (!rpAudioInitComplete && (millis() - audioWaitStartMs) < 750u) {
    serviceUsbMidiTransport();
    delay(1);
  }
  const bool audioReady = rpAudioReady;
#else
  const bool audioReady = setupRpAudio();
#endif

  Serial.printf("[SID] rp-audio=%s\n", audioReady ? "ok" : "failed");
  printPanelDebugSummary(DebugEventSource::ControlSurfaceMode, "boot");
}

void loop() {
  const uint32_t now = millis();

  processSerialSidStream(now);
  if (runtimeMode == RuntimeMode::MidiPanel) {
    serviceUsbMidiTransport();
  }
  serviceSerialSidPlayback();
  updateStatusLed(now);

  if (runtimeMode == RuntimeMode::SerialSidCompat) {
    const bool cdcConnected = serialSidCdcConnected();
    if (serialSidLastCdcConnected && !cdcConnected) {
      // Drop any unread tail bytes from the previous CDC session so the next
      // connection starts on a clean 4-byte event boundary.
      discardPendingSerialInput();
    }
    serialSidLastCdcConnected = cdcConnected;
    const bool transportIdle = serialSidTransportIdle();

    if (serialSidSawCdcConnection && !cdcConnected && transportIdle) {
      enterMidiPanelMode();
    } else if ((now - lastSerialSidRxMs) > kSerialSidIdleMs) {
      enterMidiPanelMode();
    }
  }

  serviceUsbReenumeration();

  if (runtimeMode == RuntimeMode::MidiPanel && (now - lastModRefreshMs) >= kModRefreshMs) {
    lastModRefreshMs = now;
    refreshVoiceTargets(false);
    serviceVoiceGlide();
    serviceArp(now);
  }

  if (now - lastControlPollMs < kControlPollMs) {
    return;
  }
  lastControlPollMs = now;

  ControlSurface::update();
  maybeRefreshSwitchState();
  for (uint8_t i = 0; i < static_cast<uint8_t>(ControlSurface::PotId::Count); ++i) {
    const auto id = static_cast<ControlSurface::PotId>(i);
    const auto& reading = ControlSurface::pot(id);
    if (!reading.changed) {
      continue;
    }
    if (runtimeMode != RuntimeMode::MidiPanel &&
        id != ControlSurface::PotId::Volume) {
      continue;
    }
    applyPotAssignment(id, reading);
    if (const char* label = potDebugLabel(id)) {
      printPanelDebugSummary(DebugEventSource::ControlSurfacePot, label);
    }
  }
}

#if defined(ARDUINO_ARCH_RP2040)
void setup1() {
  while (!rpAudioCoreStartRequested) {
    delay(1);
  }
  rpAudioReady = setupRpAudio();
  rpAudioInitComplete = true;
}

void loop1() {
  if (!rpAudioInitComplete || !rpAudioReady) {
    delay(1);
    return;
  }
  if (static_cast<uint32_t>(rpAudioOut.availableForWrite()) < kAudioWakeThresholdBytes) {
    delayMicroseconds(kAudioIdleSleepUs);
    return;
  }
  serviceRpAudio();
}
#endif
