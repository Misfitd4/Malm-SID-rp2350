#if !defined(ARDUINO_ARCH_RP2040)
#include "malm_engine.h"

#include <math.h>

namespace {

constexpr float kSampleRate = AUDIO_SAMPLE_RATE_EXACT;
constexpr float kHalfSampleRate = AUDIO_SAMPLE_RATE_EXACT * 0.5f;
constexpr float kSidClockHz = 985248.0f;
constexpr float kCompatCyclesPerSample = kSidClockHz / kSampleRate;
constexpr uint8_t kSidDelayAddr = 0xFF;
constexpr int kCompatOversample = 4;
constexpr float kCompatRenderSampleRate = kSampleRate * kCompatOversample;
constexpr float kCompatCyclesPerSubSample = kCompatCyclesPerSample / kCompatOversample;
constexpr float kUnisonPhaseLockTauSeconds = 0.035f;
constexpr float kUnisonPhaseLockRatioTolerance = 0.03f;

float phaseToSaw(float phase) {
  return (2.0f * phase) - 1.0f;
}

float phaseToTriangle(float phase) {
  const float saw = phaseToSaw(phase);
  return 2.0f * fabsf(saw) - 1.0f;
}

float phaseToSquare(float phase, float pulseWidth) {
  if (pulseWidth <= 0.0f || pulseWidth >= 1.0f) {
    return 0.0f;
  }
  return phase < pulseWidth ? 1.0f : -1.0f;
}

float softClip(float value) {
  return tanhf(value);
}

float wrapUnitPhase(float phase) {
  phase -= floorf(phase);
  if (phase < 0.0f) {
    phase += 1.0f;
  }
  return phase;
}

float shortestPhaseDelta(float current, float target) {
  float delta = target - current;
  if (delta > 0.5f) {
    delta -= 1.0f;
  } else if (delta < -0.5f) {
    delta += 1.0f;
  }
  return delta;
}

}  // namespace

MalmAuroraEngine::MalmAuroraEngine() : AudioStream(0, inputQueueArray_) {}

float MalmAuroraEngine::midiToFrequency(uint8_t note) {
  return 440.0f * powf(2.0f, (static_cast<int>(note) - 69) / 12.0f);
}

float MalmAuroraEngine::sidFrequencyWordToHz(uint16_t word) {
  return (static_cast<float>(word) * kSidClockHz) / 16777216.0f;
}

float MalmAuroraEngine::clamp01(float value) {
  if (value < 0.0f) return 0.0f;
  if (value > 1.0f) return 1.0f;
  return value;
}

float MalmAuroraEngine::lerp(float a, float b, float t) {
  return a + ((b - a) * t);
}

uint8_t MalmAuroraEngine::mapSidFilterMode(uint8_t sidModeBits) {
  switch (sidModeBits & 0x07u) {
    case 0x00:
      return 0;
    case 0x01:
      return 1;
    case 0x02:
      return 2;
    case 0x03:
      return 6;
    case 0x04:
      return 3;
    case 0x05:
      return 4;
    case 0x06:
      return 7;
    case 0x07:
    default:
      return 5;
  }
}

float MalmAuroraEngine::mapCompatCutoffWordToNorm(uint16_t word) {
  const float norm = clamp01(static_cast<float>(word & 0x07FFu) / 2047.0f);
  return powf(norm, 1.85f);
}

float MalmAuroraEngine::mapCompatVolumeNibble(uint8_t nibble) {
  static constexpr float kCompatVolumeTable[16] = {
      0.0f,  0.040f, 0.082f, 0.126f,
      0.174f, 0.226f, 0.282f, 0.342f,
      0.408f, 0.480f, 0.558f, 0.642f,
      0.734f, 0.832f, 0.920f, 1.000f,
  };
  return kCompatVolumeTable[nibble & 0x0Fu];
}

namespace {

float compatFilterTauSeconds(float cyclesSinceWrite) {
  if (cyclesSinceWrite < 200.0f) return 0.0100f;
  if (cyclesSinceWrite < 700.0f) return 0.0065f;
  if (cyclesSinceWrite < 2400.0f) return 0.0035f;
  if (cyclesSinceWrite < 8000.0f) return 0.0016f;
  if (cyclesSinceWrite < 22000.0f) return 0.00080f;
  return 0.00035f;
}

float compatVolumeTauSeconds(float cyclesSinceWrite) {
  if (cyclesSinceWrite < 200.0f) return 0.0140f;
  if (cyclesSinceWrite < 700.0f) return 0.0090f;
  if (cyclesSinceWrite < 2400.0f) return 0.0050f;
  if (cyclesSinceWrite < 8000.0f) return 0.0025f;
  if (cyclesSinceWrite < 22000.0f) return 0.00100f;
  return 0.00045f;
}

}  // namespace

const char* MalmAuroraEngine::waveformName(Waveform waveform) {
  switch (waveform) {
    case Waveform::Off:
      return "off";
    case Waveform::Triangle:
      return "tri";
    case Waveform::Saw:
      return "saw";
    case Waveform::Square:
      return "pulse";
    case Waveform::Noise:
    default:
      return "noise";
  }
}

const char* MalmAuroraEngine::envStageName(EnvStage stage) {
  switch (stage) {
    case EnvStage::Idle:
      return "idle";
    case EnvStage::Attack:
      return "attack";
    case EnvStage::Decay:
      return "decay";
    case EnvStage::Sustain:
      return "sustain";
    case EnvStage::Release:
    default:
      return "release";
  }
}

MalmAuroraEngine::Waveform MalmAuroraEngine::quantizeWaveform(float morph) {
  if (morph < 0.25f) return Waveform::Triangle;
  if (morph < 0.50f) return Waveform::Saw;
  if (morph < 0.75f) return Waveform::Square;
  return Waveform::Noise;
}

MalmAuroraEngine::Waveform MalmAuroraEngine::sidControlToWaveform(uint8_t control) {
  const uint8_t wave = control & 0xF0u;
  if (wave & 0x80u) return Waveform::Noise;
  if (wave & 0x40u) return Waveform::Square;
  if (wave & 0x20u) return Waveform::Saw;
  if (wave & 0x10u) return Waveform::Triangle;
  return Waveform::Off;
}

float MalmAuroraEngine::stepNoise(uint32_t& state) {
  uint32_t x = state;
  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  if (x == 0) {
    x = 0x6D2B79F5u;
  }
  state = x;
  return (static_cast<float>(x & 0xFFFFu) / 32767.5f) - 1.0f;
}

void MalmAuroraEngine::setWaveMorph(float morph) {
  waveform_ = quantizeWaveform(clamp01(morph));
  for (auto& voice : voices_) {
    if (voice.active && !voice.compatControlled) {
      voice.waveform = waveform_;
    }
  }
}

void MalmAuroraEngine::setPulseWidth(float pulseWidth) {
  pulseWidth_ = clamp01(pulseWidth);
  for (auto& voice : voices_) {
    if (voice.active && !voice.compatControlled) {
      voice.pulseWidth = pulseWidth_;
    }
  }
}

void MalmAuroraEngine::setDetuneCents(float cents) {
  detuneCents_ = cents;
}

void MalmAuroraEngine::setSubMix(float mix) {
  subMix_ = clamp01(mix);
}

void MalmAuroraEngine::setGlideMs(float ms) {
  glideMs_ = ms < 0.0f ? 0.0f : ms;
}

void MalmAuroraEngine::setCutoffNormalized(float normalized) {
  cutoffNorm_ = clamp01(normalized);
}

void MalmAuroraEngine::setResonance(float normalized) {
  resonanceNorm_ = clamp01(normalized);
}

void MalmAuroraEngine::setFilterMode(uint8_t mode) {
  filterMode_ = mode;
}

void MalmAuroraEngine::setAttackMs(float ms) {
  attackMs_ = ms < 0.0f ? 0.0f : ms;
  for (auto& voice : voices_) {
    if (voice.active && !voice.compatControlled) {
      voice.attackMs = attackMs_;
    }
  }
}

void MalmAuroraEngine::setDecayMs(float ms) {
  decayMs_ = ms < 0.0f ? 0.0f : ms;
  for (auto& voice : voices_) {
    if (voice.active && !voice.compatControlled) {
      voice.decayMs = decayMs_;
    }
  }
}

void MalmAuroraEngine::setSustain(float normalized) {
  sustainLevel_ = clamp01(normalized);
  for (auto& voice : voices_) {
    if (voice.active && !voice.compatControlled) {
      voice.sustainLevel = sustainLevel_;
    }
  }
}

void MalmAuroraEngine::setReleaseMs(float ms) {
  releaseMs_ = ms < 0.0f ? 0.0f : ms;
  for (auto& voice : voices_) {
    if (voice.active && !voice.compatControlled) {
      voice.releaseMs = releaseMs_;
    }
  }
}

void MalmAuroraEngine::setDrive(float amount) {
  if (amount < 1.0f) amount = 1.0f;
  drive_ = amount;
}

void MalmAuroraEngine::setMasterGain(float gain) {
  if (gain < 0.0f) gain = 0.0f;
  masterGain_ = gain;
}

void MalmAuroraEngine::setCompatMode(bool enabled) {
  compatMode_ = enabled;
  clearCompatSidState();
  filterIc1eq_ = 0.0f;
  filterIc2eq_ = 0.0f;
  if (!enabled) {
    resetCompatVoices();
  }
}

void MalmAuroraEngine::setSingleOscillatorMode(bool enabled) {
  singleOscillatorMode_ = enabled;
}

void MalmAuroraEngine::setUnisonPhaseLockEnabled(bool enabled) {
  unisonPhaseLockEnabled_ = enabled;
}

void MalmAuroraEngine::clearCompatSidState() {
  noInterrupts();
  compatQueueHead_ = 0;
  compatQueueTail_ = 0;
  compatQueueCount_ = 0;
  compatTimedEventValid_ = false;
  compatCyclesUntilEvent_ = 0.0f;
  compatQueueHighWater_ = 0;
  compatDroppedEvents_ = 0;
  compatLateEventCount_ = 0;
  compatMaxLateCycles_ = 0.0f;
  compatMaxEventsPerService_ = 0;
  compatPlaybackStarted_ = false;
  compatFilterCyclesSinceWrite_ = 1000000.0f;
  compatVolumeCyclesSinceWrite_ = 1000000.0f;
  compatPeakCutoffLag_ = 0.0f;
  compatPeakVolumeLag_ = 0.0f;
  interrupts();

  memset(compatSidRegisters_, 0, sizeof(compatSidRegisters_));
  memset(compatSidGates_, 0, sizeof(compatSidGates_));
  compatCutoffWord_ = 0;
  compatCutoffCurrent_ = 0.0f;
  compatCutoffTarget_ = 0.0f;
  compatCutoffInitialized_ = false;
  compatResonanceNibble_ = 0;
  compatVolumeNibble_ = 0;
  compatVolumeCurrent_ = 0.0f;
  compatVolumeTarget_ = 0.0f;
  compatFilterRouteMask_ = 0;
  compatVoice3Off_ = false;
}

void MalmAuroraEngine::resetCompatVoices() {
  for (uint8_t i = 0; i < 3 && i < kVoiceCount; ++i) {
    voices_[i].compatControlled = false;
    voices_[i].active = false;
    voices_[i].held = false;
    voices_[i].velocity = 1.0f;
    voices_[i].stage = EnvStage::Idle;
    voices_[i].envelope = 0.0f;
    voices_[i].currentFreq = 0.0f;
    voices_[i].targetFreq = 0.0f;
    voices_[i].waveform = waveform_;
    voices_[i].syncEnabled = false;
    voices_[i].ringEnabled = false;
    voices_[i].testEnabled = false;
    voices_[i].noiseStateA = 0x13579BDFu ^ (0x1020304u * (i + 1u));
    voices_[i].noiseStateB = 0x2468ACE1u ^ (0x01020408u * (i + 1u));
    voices_[i].noiseValueA = stepNoise(voices_[i].noiseStateA);
    voices_[i].noiseValueB = stepNoise(voices_[i].noiseStateB);
  }
}

bool MalmAuroraEngine::enqueueCompatSidEvent(uint16_t deltaCycles, uint8_t addr, uint8_t value) {
  if (!(addr <= 0x18u || addr == kSidDelayAddr)) {
    return false;
  }

  noInterrupts();
  const bool overflow = compatQueueCount_ >= kCompatQueueCapacity;
  if (overflow) {
    compatQueueHead_ = (compatQueueHead_ + 1u) % kCompatQueueCapacity;
    --compatQueueCount_;
    ++compatDroppedEvents_;
  }

  compatQueue_[compatQueueTail_] = {deltaCycles, addr, value};
  compatQueueTail_ = (compatQueueTail_ + 1u) % kCompatQueueCapacity;
  ++compatQueueCount_;
  if (compatQueueCount_ > compatQueueHighWater_) {
    compatQueueHighWater_ = compatQueueCount_;
  }
  interrupts();
  return !overflow;
}

bool MalmAuroraEngine::popCompatSidEvent(CompatSidEvent& event) {
  if (compatQueueCount_ == 0) {
    return false;
  }

  event = compatQueue_[compatQueueHead_];
  compatQueueHead_ = (compatQueueHead_ + 1u) % kCompatQueueCapacity;
  --compatQueueCount_;
  return true;
}

void MalmAuroraEngine::setCompatVoiceFrequency(uint8_t voice, float hz) {
  if (voice >= 3 || voice >= kVoiceCount) return;
  auto& v = voices_[voice];
  v.compatControlled = true;
  if (hz < 0.0f) hz = 0.0f;
  v.targetFreq = hz;
  if (!v.active || glideMs_ <= 0.5f) {
    v.currentFreq = hz;
  }
}

void MalmAuroraEngine::setCompatVoiceGate(uint8_t voice, bool gate) {
  if (voice >= 3 || voice >= kVoiceCount) return;
  auto& v = voices_[voice];
  v.compatControlled = true;
  if (gate) {
    v.active = true;
    v.held = true;
    v.velocity = 1.0f;
    v.stage = EnvStage::Attack;
    if (v.currentFreq <= 0.0f) {
      v.currentFreq = v.targetFreq;
    }
  } else {
    v.held = false;
    if (v.active) {
      v.stage = EnvStage::Release;
    }
  }
}

void MalmAuroraEngine::setCompatVoiceWaveMorph(uint8_t voice, float morph) {
  if (voice >= 3 || voice >= kVoiceCount) return;
  voices_[voice].compatControlled = true;
  voices_[voice].waveform = morph < 0.0f ? Waveform::Off : quantizeWaveform(clamp01(morph));
}

void MalmAuroraEngine::setCompatVoicePulseWidth(uint8_t voice, float pulseWidth) {
  if (voice >= 3 || voice >= kVoiceCount) return;
  auto& v = voices_[voice];
  v.compatControlled = true;
  v.pulseWidth = clamp01(pulseWidth);
  if (v.pulseWidth < 0.06f) v.pulseWidth = 0.06f;
  if (v.pulseWidth > 0.94f) v.pulseWidth = 0.94f;
}

void MalmAuroraEngine::setCompatVoiceAdsr(
    uint8_t voice, float attackMs, float decayMs, float sustain, float releaseMs) {
  if (voice >= 3 || voice >= kVoiceCount) return;
  auto& v = voices_[voice];
  v.compatControlled = true;
  v.attackMs = attackMs < 0.0f ? 0.0f : attackMs;
  v.decayMs = decayMs < 0.0f ? 0.0f : decayMs;
  v.sustainLevel = clamp01(sustain);
  v.releaseMs = releaseMs < 0.0f ? 0.0f : releaseMs;
}

void MalmAuroraEngine::setCompatMasterLevel(float level) {
  compatMasterLevel_ = clamp01(level);
}

void MalmAuroraEngine::getDebugState(DebugState& state) const {
  state = {};
  state.compatMode = compatMode_;
  state.waveform = waveformName(waveform_);
  state.pulseWidth = pulseWidth_;
  state.detuneCents = detuneCents_;
  state.glideMs = glideMs_;
  state.cutoffNorm = cutoffNorm_;
  state.resonanceNorm = resonanceNorm_;
  state.filterMode = filterMode_;
  state.attackMs = attackMs_;
  state.decayMs = decayMs_;
  state.sustainLevel = sustainLevel_;
  state.releaseMs = releaseMs_;
  state.drive = drive_;
  state.masterGain = masterGain_;
  state.compatCutoffWord = compatCutoffWord_;
  state.compatCutoffCurrent = compatCutoffCurrent_;
  state.compatCutoffTarget = compatCutoffTarget_;
  state.compatResonanceNibble = compatResonanceNibble_;
  state.compatVolumeNibble = compatVolumeNibble_;
  state.compatVolumeCurrent = compatVolumeCurrent_;
  state.compatVolumeTarget = compatVolumeTarget_;
  state.compatFilterRouteMask = compatFilterRouteMask_;
  state.compatVoice3Off = compatVoice3Off_;
  state.compatQueueDepth = compatQueueCount_;
  state.compatQueueHighWater = compatQueueHighWater_;
  state.compatDroppedEvents = compatDroppedEvents_;
  state.compatLateEventCount = compatLateEventCount_;
  state.compatMaxLateCycles = compatMaxLateCycles_;
  state.compatMaxEventsPerService = compatMaxEventsPerService_;
  state.compatFilterCyclesSinceWrite = compatFilterCyclesSinceWrite_;
  state.compatVolumeCyclesSinceWrite = compatVolumeCyclesSinceWrite_;
  state.compatPeakCutoffLag = compatPeakCutoffLag_;
  state.compatPeakVolumeLag = compatPeakVolumeLag_;

  for (uint8_t i = 0; i < kVoiceCount; ++i) {
    state.voices[i].active = voices_[i].active;
    state.voices[i].held = voices_[i].held;
    state.voices[i].note = voices_[i].note;
    state.voices[i].currentFreq = voices_[i].currentFreq;
    state.voices[i].targetFreq = voices_[i].targetFreq;
    state.voices[i].envelope = voices_[i].envelope;
    state.voices[i].pulseWidth = voices_[i].pulseWidth;
    state.voices[i].waveform = waveformName(voices_[i].waveform);
    state.voices[i].stage = envStageName(voices_[i].stage);
  }
}

MalmAuroraEngine::Voice* MalmAuroraEngine::allocateVoice(uint8_t note) {
  for (auto& voice : voices_) {
    if (voice.active && voice.note == note) {
      return &voice;
    }
  }

  for (auto& voice : voices_) {
    if (!voice.active) {
      return &voice;
    }
  }

  Voice* quietest = &voices_[0];
  for (auto& voice : voices_) {
    if (voice.envelope < quietest->envelope) {
      quietest = &voice;
    }
  }
  return quietest;
}

void MalmAuroraEngine::startVoice(Voice& voice, uint8_t note, uint8_t velocity) {
  const float frequency = midiToFrequency(note);
  const bool wasActive = voice.active;

  voice.active = true;
  voice.held = true;
  voice.note = note;
  voice.velocity = static_cast<float>(velocity) / 127.0f;
  voice.waveform = waveform_;
  voice.pulseWidth = pulseWidth_;
  voice.attackMs = attackMs_;
  voice.decayMs = decayMs_;
  voice.sustainLevel = sustainLevel_;
  voice.releaseMs = releaseMs_;
  voice.compatControlled = false;
  voice.syncEnabled = false;
  voice.ringEnabled = false;
  voice.testEnabled = false;
  voice.stage = EnvStage::Attack;
  if (!wasActive) {
    voice.noiseValueA = stepNoise(voice.noiseStateA);
    voice.noiseValueB = stepNoise(voice.noiseStateB);
  }

  if (!wasActive || glideMs_ <= 0.5f) {
    voice.currentFreq = frequency;
  }
  voice.targetFreq = frequency;
  if (!wasActive) {
    voice.envelope = 0.0f;
  }
}

void MalmAuroraEngine::releaseVoice(Voice& voice) {
  voice.held = false;
  if (voice.active) {
    voice.stage = EnvStage::Release;
  }
}

void MalmAuroraEngine::noteOn(uint8_t note, uint8_t velocity) {
  Voice* voice = allocateVoice(note);
  if (voice != nullptr) {
    startVoice(*voice, note, velocity);
  }
}

void MalmAuroraEngine::triggerVoiceSlot(uint8_t slot, uint8_t note, uint8_t velocity) {
  if (slot >= kVoiceCount) {
    return;
  }
  startVoice(voices_[slot], note, velocity);
}

void MalmAuroraEngine::releaseVoiceSlot(uint8_t slot) {
  if (slot >= kVoiceCount) {
    return;
  }
  releaseVoice(voices_[slot]);
}

void MalmAuroraEngine::silenceVoiceSlot(uint8_t slot) {
  if (slot >= kVoiceCount) {
    return;
  }
  auto& voice = voices_[slot];
  voice.active = false;
  voice.held = false;
  voice.envelope = 0.0f;
  voice.stage = EnvStage::Idle;
  voice.currentFreq = 0.0f;
  voice.targetFreq = 0.0f;
  voice.note = 0;
}

void MalmAuroraEngine::setVoiceTargetFrequency(uint8_t slot, float hz) {
  if (slot >= kVoiceCount) {
    return;
  }
  auto& voice = voices_[slot];
  if (!voice.active) {
    return;
  }
  if (hz < 0.0f) {
    hz = 0.0f;
  }
  voice.targetFreq = hz;
}

void MalmAuroraEngine::noteOff(uint8_t note) {
  for (auto& voice : voices_) {
    if (voice.active && voice.note == note && voice.held) {
      releaseVoice(voice);
    }
  }
}

void MalmAuroraEngine::allNotesOff() {
  for (auto& voice : voices_) {
    voice.held = false;
    voice.stage = EnvStage::Release;
  }
}

void MalmAuroraEngine::serviceCompatSidEvents(float cyclesStep) {
  if (!compatMode_) {
    return;
  }

  uint16_t eventsProcessed = 0;

  if (!compatPlaybackStarted_) {
    if (compatQueueCount_ < kCompatStartQueueThreshold) {
      return;
    }
    compatPlaybackStarted_ = true;
  }

  if (!compatTimedEventValid_) {
    if (!popCompatSidEvent(compatTimedEvent_)) {
      return;
    }
    compatCyclesUntilEvent_ = static_cast<float>(compatTimedEvent_.deltaCycles);
    compatTimedEventValid_ = true;
  }

  compatCyclesUntilEvent_ -= cyclesStep;
  while (compatTimedEventValid_ && compatCyclesUntilEvent_ <= 0.0f) {
    ++eventsProcessed;
    const float lateCycles = -compatCyclesUntilEvent_;
    if (lateCycles > 0.0f) {
      ++compatLateEventCount_;
      if (lateCycles > compatMaxLateCycles_) {
        compatMaxLateCycles_ = lateCycles;
      }
    }
    if (compatTimedEvent_.addr != kSidDelayAddr) {
      applyCompatSidWrite(compatTimedEvent_.addr, compatTimedEvent_.value);
    }

    if (!popCompatSidEvent(compatTimedEvent_)) {
      compatTimedEventValid_ = false;
      break;
    }
    compatCyclesUntilEvent_ += static_cast<float>(compatTimedEvent_.deltaCycles);
  }

  if (eventsProcessed > compatMaxEventsPerService_) {
    compatMaxEventsPerService_ = eventsProcessed;
  }
}

void MalmAuroraEngine::updateCompatSidVoice(uint8_t voiceIndex) {
  static constexpr float kSidAttackMs[16] = {
      2.0f,    8.0f,    16.0f,   24.0f,
      38.0f,   56.0f,   68.0f,   80.0f,
      100.0f,  250.0f,  500.0f,  800.0f,
      1000.0f, 3000.0f, 5000.0f, 8000.0f,
  };
  static constexpr float kSidDecayReleaseMs[16] = {
      6.0f,    24.0f,   48.0f,   72.0f,
      114.0f,  168.0f,  204.0f,  240.0f,
      300.0f,  750.0f,  1500.0f, 2400.0f,
      3000.0f, 9000.0f, 15000.0f, 24000.0f,
  };

  if (voiceIndex >= 3 || voiceIndex >= kVoiceCount) {
    return;
  }

  const uint8_t base = voiceIndex * 7u;
  const uint16_t freqWord =
      static_cast<uint16_t>(compatSidRegisters_[base]) |
      (static_cast<uint16_t>(compatSidRegisters_[base + 1]) << 8);
  const uint16_t pulseWord =
      static_cast<uint16_t>(compatSidRegisters_[base + 2]) |
      ((static_cast<uint16_t>(compatSidRegisters_[base + 3] & 0x0Fu)) << 8);
  const uint8_t control = compatSidRegisters_[base + 4];
  const uint8_t ad = compatSidRegisters_[base + 5];
  const uint8_t sr = compatSidRegisters_[base + 6];
  const bool gate = (control & 0x01u) != 0;

  setCompatVoiceFrequency(voiceIndex, sidFrequencyWordToHz(freqWord));
  const auto waveform = sidControlToWaveform(control);
  const auto previousWaveform = voices_[voiceIndex].waveform;
  voices_[voiceIndex].compatControlled = true;
  voices_[voiceIndex].waveform = waveform;
  voices_[voiceIndex].syncEnabled = (control & 0x02u) != 0;
  voices_[voiceIndex].ringEnabled = (control & 0x04u) != 0;
  voices_[voiceIndex].testEnabled = (control & 0x08u) != 0;
  if (voices_[voiceIndex].testEnabled) {
    voices_[voiceIndex].phaseA = 0.0f;
  }
  setCompatVoicePulseWidth(voiceIndex, 0.08f + (0.84f * clamp01(static_cast<float>(pulseWord & 0x0FFFu) / 4095.0f)));
  setCompatVoiceAdsr(
      voiceIndex,
      kSidAttackMs[(ad >> 4) & 0x0Fu],
      kSidDecayReleaseMs[ad & 0x0Fu],
      static_cast<float>((sr >> 4) & 0x0Fu) / 15.0f,
      kSidDecayReleaseMs[sr & 0x0Fu]);

  const bool waveformReappeared =
      gate && previousWaveform == Waveform::Off && waveform != Waveform::Off;
  const bool gateStateStale =
      gate && (!voices_[voiceIndex].active || !voices_[voiceIndex].held);

  if (gate != compatSidGates_[voiceIndex] || waveformReappeared || gateStateStale) {
    compatSidGates_[voiceIndex] = gate;
    setCompatVoiceGate(voiceIndex, gate);
  }
}

void MalmAuroraEngine::updateCompatSidFilter() {
  compatCutoffWord_ =
      ((static_cast<uint16_t>(compatSidRegisters_[0x16] & 0x07u)) << 8) |
      static_cast<uint16_t>(compatSidRegisters_[0x15]);
  compatCutoffTarget_ = mapCompatCutoffWordToNorm(compatCutoffWord_);
  if (!compatCutoffInitialized_) {
    compatCutoffCurrent_ = compatCutoffTarget_;
    compatCutoffInitialized_ = true;
  }
  compatResonanceNibble_ = (compatSidRegisters_[0x17] >> 4) & 0x0Fu;
  compatFilterRouteMask_ = compatSidRegisters_[0x17] & 0x07u;
  compatVolumeNibble_ = compatSidRegisters_[0x18] & 0x0Fu;
  compatVolumeTarget_ = mapCompatVolumeNibble(compatVolumeNibble_);
  compatVoice3Off_ = (compatSidRegisters_[0x18] & 0x80u) != 0;

  setResonance(0.0f);
  setFilterMode(mapSidFilterMode((compatSidRegisters_[0x18] >> 4) & 0x07u));
}

void MalmAuroraEngine::applyCompatSidWrite(uint8_t addr, uint8_t value) {
  if (addr > 0x18u) {
    return;
  }

  if (addr >= 0x15u && addr <= 0x18u) {
    compatFilterCyclesSinceWrite_ = 0.0f;
    if (addr == 0x18u) {
      compatVolumeCyclesSinceWrite_ = 0.0f;
    }
  }

  compatSidRegisters_[addr] = value;
  if (addr <= 0x06u) {
    updateCompatSidVoice(0);
    return;
  }
  if (addr <= 0x0Du) {
    updateCompatSidVoice(1);
    return;
  }
  if (addr <= 0x14u) {
    updateCompatSidVoice(2);
    return;
  }
  updateCompatSidFilter();
}

float MalmAuroraEngine::updateEnvelope(Voice& voice, float sampleRate) {
  switch (voice.stage) {
    case EnvStage::Idle:
      voice.envelope = 0.0f;
      voice.active = false;
      return 0.0f;
    case EnvStage::Attack: {
      const float attackSamples = (voice.attackMs * 0.001f * sampleRate);
      const float step = attackSamples <= 1.0f ? 1.0f : 1.0f / attackSamples;
      voice.envelope += step;
      if (voice.envelope >= 1.0f) {
        voice.envelope = 1.0f;
        voice.stage = EnvStage::Decay;
      }
      break;
    }
    case EnvStage::Decay: {
      const float decaySamples = (voice.decayMs * 0.001f * sampleRate);
      const float step =
          decaySamples <= 1.0f ? 1.0f : (1.0f - voice.sustainLevel) / decaySamples;
      voice.envelope -= step;
      if (voice.envelope <= voice.sustainLevel) {
        voice.envelope = voice.sustainLevel;
        voice.stage = voice.held ? EnvStage::Sustain : EnvStage::Release;
      }
      break;
    }
    case EnvStage::Sustain:
      voice.envelope = voice.sustainLevel;
      if (!voice.held) {
        voice.stage = EnvStage::Release;
      }
      break;
    case EnvStage::Release: {
      if (isinf(voice.releaseMs)) {
        break;
      }
      const float releaseSamples = (voice.releaseMs * 0.001f * sampleRate);
      const float step =
          releaseSamples <= 1.0f ? 1.0f : fmaxf(voice.envelope, voice.sustainLevel) / releaseSamples;
      voice.envelope -= step;
      if (voice.envelope <= 0.0001f) {
        voice.envelope = 0.0f;
        voice.stage = EnvStage::Idle;
        voice.active = false;
      }
      break;
    }
  }

  return voice.envelope;
}

float MalmAuroraEngine::renderOscWave(
    float phase, Waveform waveform, float pulseWidth, float noiseValue) const {
  switch (waveform) {
    case Waveform::Off:
      return 0.0f;
    case Waveform::Triangle:
      return phaseToTriangle(phase);
    case Waveform::Saw:
      return phaseToSaw(phase);
    case Waveform::Square:
      return phaseToSquare(phase, pulseWidth);
    case Waveform::Noise:
    default:
      return noiseValue;
  }
}

float MalmAuroraEngine::renderVoice(Voice& voice, uint8_t voiceIndex, float sampleRate) {
  const bool compatVoice = compatMode_ && voice.compatControlled;
  const bool pureNoiseVoice = voice.waveform == Waveform::Noise;
  const float detuneRatio =
      (compatVoice || pureNoiseVoice) ? 1.0f : powf(2.0f, detuneCents_ / 1200.0f);
  const float glideTau = glideMs_ <= 0.5f ? 0.0f : (glideMs_ * 0.001f) / 3.0f;
  if (glideTau > 0.0f) {
    const float alpha = 1.0f - expf(-1.0f / (glideTau * sampleRate));
    voice.currentFreq += (voice.targetFreq - voice.currentFreq) * alpha;
  } else {
    voice.currentFreq = voice.targetFreq;
  }

  const float freqA = voice.currentFreq;
  const float freqB = voice.currentFreq * detuneRatio;
  const float freqSub = voice.currentFreq * 0.5f;

  const float prevPhaseA = voice.phaseA;
  const float prevPhaseB = voice.phaseB;
  voice.phaseA += freqA / sampleRate;
  voice.phaseB += freqB / sampleRate;
  voice.phaseSub += freqSub / sampleRate;
  if (voice.phaseA >= 1.0f) {
    voice.phaseA -= 1.0f;
  }
  if (voice.phaseB >= 1.0f) {
    voice.phaseB -= 1.0f;
  }
  if (voice.phaseSub >= 1.0f) voice.phaseSub -= 1.0f;

  if (singleOscillatorMode_ &&
      unisonPhaseLockEnabled_ &&
      !compatVoice &&
      voiceIndex > 0 &&
      voices_[0].active &&
      voices_[0].currentFreq > 0.0f &&
      voice.currentFreq > 0.0f) {
    const float ratio = voice.currentFreq / voices_[0].currentFreq;
    float expectedRatio = 0.0f;
    if (fabsf(ratio - 1.0f) <= kUnisonPhaseLockRatioTolerance) {
      expectedRatio = 1.0f;
    } else if (fabsf(ratio - 2.0f) <= kUnisonPhaseLockRatioTolerance) {
      expectedRatio = 2.0f;
    } else if (fabsf(ratio - 0.5f) <= kUnisonPhaseLockRatioTolerance) {
      expectedRatio = 0.5f;
    }

    if (expectedRatio > 0.0f) {
      const float targetPhase = wrapUnitPhase(voices_[0].phaseA * expectedRatio);
      const float phaseLockAlpha =
          1.0f - expf(-1.0f / (kUnisonPhaseLockTauSeconds * sampleRate));
      voice.phaseA = wrapUnitPhase(voice.phaseA +
                                   (shortestPhaseDelta(voice.phaseA, targetPhase) * phaseLockAlpha));
    }
  }

  if (voice.waveform == Waveform::Noise) {
    if (voice.phaseA < prevPhaseA) {
      voice.noiseValueA = stepNoise(voice.noiseStateA);
    }
    if (voice.phaseB < prevPhaseB) {
      voice.noiseValueB = stepNoise(voice.noiseStateB);
    }
  }

  const float oscA =
      renderOscWave(voice.phaseA, voice.waveform, voice.pulseWidth, voice.noiseValueA);
  float mix = 0.0f;
  if (compatVoice || pureNoiseVoice || singleOscillatorMode_) {
    mix = 0.72f * oscA;
  } else {
    const float oscB =
        renderOscWave(voice.phaseB, voice.waveform, voice.pulseWidth, voice.noiseValueB);
    const float sub = phaseToSquare(voice.phaseSub, 0.5f);
    mix = (0.45f * oscA) + (0.38f * oscB) + (subMix_ * sub);
  }
  return mix * voice.envelope * voice.velocity;
}

float MalmAuroraEngine::processFilter(float inputSample, float sampleRate) {
  if (filterMode_ == 0) {
    return inputSample;
  }

  const float cutoffNorm = compatMode_ ? compatCutoffCurrent_ : cutoffNorm_;
  const float cutoffHz =
      30.0f * powf((12000.0f / 30.0f), cutoffNorm);
  const float halfSampleRate = sampleRate * 0.5f;
  const float normalizedCutoff = fminf(cutoffHz, halfSampleRate * 0.9f);
  const float g = tanf(3.14159265359f * normalizedCutoff / sampleRate);
  const float k = 2.0f - (1.85f * resonanceNorm_);
  const float a1 = 1.0f / (1.0f + g * (g + k));
  const float v1 = (g * (inputSample - filterIc2eq_) + filterIc1eq_) * a1;
  const float v2 = filterIc2eq_ + (g * v1);
  filterIc1eq_ = (2.0f * v1) - filterIc1eq_;
  filterIc2eq_ = (2.0f * v2) - filterIc2eq_;

  const float low = v2;
  const float band = v1;
  const float high = inputSample - (k * band) - low;
  const float notch = low + high;

  switch (filterMode_) {
    case 1:
      return low;
    case 2:
      return band;
    case 3:
      return high;
    case 4:
      return notch;
    case 5:
      return 0.6f * low + 0.4f * high;
    case 6:
      return 0.6f * band + 0.4f * low;
    case 7:
      return 0.6f * band + 0.4f * high;
    default:
      return inputSample;
  }
}

void MalmAuroraEngine::update() {
  audio_block_t* block = allocate();
  if (block == nullptr) {
    return;
  }

  for (int i = 0; i < AUDIO_BLOCK_SAMPLES; ++i) {
    const bool compat = compatMode_;
    const int subSteps = compat ? kCompatOversample : 1;
    const float renderSampleRate = compat ? kCompatRenderSampleRate : kSampleRate;
    const float cyclesStep = compat ? kCompatCyclesPerSubSample : 0.0f;
    float out = 0.0f;

    for (int sub = 0; sub < subSteps; ++sub) {
      if (compat) {
        compatFilterCyclesSinceWrite_ += cyclesStep;
        compatVolumeCyclesSinceWrite_ += cyclesStep;
        serviceCompatSidEvents(cyclesStep);
        const float cutoffTau = compatFilterTauSeconds(compatFilterCyclesSinceWrite_);
        const float cutoffAlpha = 1.0f - expf(-1.0f / (cutoffTau * renderSampleRate));
        compatCutoffCurrent_ += (compatCutoffTarget_ - compatCutoffCurrent_) * cutoffAlpha;
        const float cutoffLag = fabsf(compatCutoffTarget_ - compatCutoffCurrent_);
        if (cutoffLag > compatPeakCutoffLag_) {
          compatPeakCutoffLag_ = cutoffLag;
        }
        const float volumeTau = compatVolumeTauSeconds(compatVolumeCyclesSinceWrite_);
        const float volumeAlpha = 1.0f - expf(-1.0f / (volumeTau * renderSampleRate));
        compatVolumeCurrent_ += (compatVolumeTarget_ - compatVolumeCurrent_) * volumeAlpha;
        const float volumeLag = fabsf(compatVolumeTarget_ - compatVolumeCurrent_);
        if (volumeLag > compatPeakVolumeLag_) {
          compatPeakVolumeLag_ = volumeLag;
        }
      }

      float dryMix = 0.0f;
      float filteredInput = 0.0f;
      bool compatAdvance[3] = {false, false, false};
      float compatPrevPhase[3] = {0.0f, 0.0f, 0.0f};
      bool compatSourceRise[3] = {false, false, false};
      for (uint8_t voiceIndex = 0; voiceIndex < kVoiceCount; ++voiceIndex) {
        auto& voice = voices_[voiceIndex];
        const bool compatVoice = compat && voice.compatControlled && voiceIndex < 3u;
        if (compatVoice) {
          updateEnvelope(voice, renderSampleRate);
          const float glideTau = glideMs_ <= 0.5f ? 0.0f : (glideMs_ * 0.001f) / 3.0f;
          if (glideTau > 0.0f) {
            const float alpha = 1.0f - expf(-1.0f / (glideTau * renderSampleRate));
            voice.currentFreq += (voice.targetFreq - voice.currentFreq) * alpha;
          } else {
            voice.currentFreq = voice.targetFreq;
          }

          const bool oscillatorRunning =
              !voice.testEnabled && voice.waveform != Waveform::Off && voice.currentFreq > 0.0f;
          if (voice.testEnabled) {
            voice.phaseA = 0.0f;
          }
          if (oscillatorRunning) {
            compatAdvance[voiceIndex] = true;
            compatPrevPhase[voiceIndex] = voice.phaseA;
            voice.phaseA += voice.currentFreq / renderSampleRate;
            if (voice.phaseA >= 1.0f) {
              voice.phaseA -= 1.0f;
            }
          }
          continue;
        }

        if (!voice.active) {
          continue;
        }
        if (updateEnvelope(voice, renderSampleRate) <= 0.0f && !voice.active) {
          continue;
        }
        const float voiceSample = renderVoice(voice, voiceIndex, renderSampleRate);
        if (!compatVoice) {
          filteredInput += voiceSample;
        }
      }

      for (uint8_t voiceIndex = 0; voiceIndex < 3u; ++voiceIndex) {
        if (!compatAdvance[voiceIndex]) {
          continue;
        }
        const uint8_t sourceIndex = (voiceIndex + 2u) % 3u;
        compatSourceRise[voiceIndex] =
            compatAdvance[sourceIndex] &&
            compatPrevPhase[sourceIndex] < 0.5f &&
            voices_[sourceIndex].phaseA >= 0.5f;
      }

      for (uint8_t voiceIndex = 0; voiceIndex < 3u; ++voiceIndex) {
        auto& voice = voices_[voiceIndex];
        if (!voice.compatControlled) {
          continue;
        }
        if (voice.syncEnabled && compatSourceRise[voiceIndex]) {
          voice.phaseA = 0.0f;
        }
        if (voice.waveform == Waveform::Noise &&
            (voice.phaseA < compatPrevPhase[voiceIndex] ||
             (voice.syncEnabled && compatSourceRise[voiceIndex]))) {
          voice.noiseValueA = stepNoise(voice.noiseStateA);
        }

        float oscA = voice.testEnabled
                         ? 0.0f
                         : renderOscWave(
                               voice.phaseA, voice.waveform, voice.pulseWidth, voice.noiseValueA);
        if (voice.ringEnabled && voice.waveform == Waveform::Triangle) {
          const uint8_t sourceIndex = (voiceIndex + 2u) % 3u;
          if (voices_[sourceIndex].phaseA >= 0.5f) {
            oscA = -oscA;
          }
        }

        const float voiceSample = 0.72f * oscA * voice.envelope * voice.velocity;

        const uint8_t routeBit = 1u << voiceIndex;
        const bool routedToFilter = (compatFilterRouteMask_ & routeBit) != 0;
        const bool mutedVoice3 = (voiceIndex == 2u) && compatVoice3Off_ && !routedToFilter;
        if (mutedVoice3) {
          continue;
        }

        if (routedToFilter) {
          filteredInput += voiceSample;
        } else {
          dryMix += voiceSample;
        }
      }

      const float drive = compat ? 1.0f : drive_;
      filteredInput = softClip(filteredInput * drive);
      float filtered = 0.0f;
      if (!compat) {
        filtered = processFilter(filteredInput, renderSampleRate);
      } else if (filterMode_ != 0) {
        filtered = processFilter(filteredInput, renderSampleRate);
      }

      out += dryMix + filtered;
    }

    out /= static_cast<float>(subSteps);
    const float compatVolume =
        compatMode_ ? (compatMasterLevel_ * compatVolumeCurrent_) : 1.0f;
    const float finalGain = compatMode_ ? (masterGain_ * compatVolume) : masterGain_;
    out *= finalGain;
    if (out > 1.0f) out = 1.0f;
    if (out < -1.0f) out = -1.0f;
    block->data[i] = static_cast<int16_t>(out * 32767.0f);
  }

  transmit(block, 0);
  release(block);
}

#endif
