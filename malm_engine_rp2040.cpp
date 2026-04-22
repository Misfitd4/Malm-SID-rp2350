#include "malm_engine.h"

#if defined(ARDUINO_ARCH_RP2040)

#include <math.h>

namespace {

constexpr float kSampleRate = 44100.0f;
constexpr float kPi = 3.14159265359f;
constexpr float kVoiceMixScale = 0.75f;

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

float snapSmall(float value) {
  return fabsf(value) < 1.0e-8f ? 0.0f : value;
}

}  // namespace

MalmAuroraEngine::MalmAuroraEngine() {
  for (auto& voice : voices_) {
    voice.waveform = waveform_;
    voice.noiseValueA = stepNoise(voice.noiseStateA);
  }
}

float MalmAuroraEngine::midiToFrequency(uint8_t note) {
  return 440.0f * powf(2.0f, (static_cast<int>(note) - 69) / 12.0f);
}

float MalmAuroraEngine::clamp01(float value) {
  if (value < 0.0f) return 0.0f;
  if (value > 1.0f) return 1.0f;
  return value;
}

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
}

void MalmAuroraEngine::setSingleOscillatorMode(bool enabled) {
  singleOscillatorMode_ = enabled;
}

void MalmAuroraEngine::setUnisonPhaseLockEnabled(bool enabled) {
  unisonPhaseLockEnabled_ = enabled;
}

void MalmAuroraEngine::resetCompatVoices() {}
void MalmAuroraEngine::setCompatVoiceFrequency(uint8_t, float) {}
void MalmAuroraEngine::setCompatVoiceGate(uint8_t, bool) {}
void MalmAuroraEngine::setCompatVoiceWaveMorph(uint8_t, float) {}
void MalmAuroraEngine::setCompatVoicePulseWidth(uint8_t, float) {}
void MalmAuroraEngine::setCompatVoiceAdsr(uint8_t, float, float, float, float) {}

void MalmAuroraEngine::setCompatMasterLevel(float level) {
  compatMasterLevel_ = clamp01(level);
}

bool MalmAuroraEngine::enqueueCompatSidEvent(uint16_t, uint8_t, uint8_t) {
  return false;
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
  state.compatVolumeCurrent = compatMasterLevel_;
  state.compatVolumeTarget = compatMasterLevel_;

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
  voice.phaseA = 0.0f;
  voice.phaseB = 0.0f;
  voice.phaseSub = 0.0f;
  voice.noiseValueA = stepNoise(voice.noiseStateA);

  if (!wasActive || glideMs_ <= 0.5f) {
    voice.currentFreq = frequency;
  }
  voice.targetFreq = frequency;
  voice.envelope = 0.0f;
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
  if (slot < kVoiceCount) {
    startVoice(voices_[slot], note, velocity);
  }
}

void MalmAuroraEngine::releaseVoiceSlot(uint8_t slot) {
  if (slot < kVoiceCount) {
    releaseVoice(voices_[slot]);
  }
}

void MalmAuroraEngine::silenceVoiceSlot(uint8_t slot) {
  if (slot >= kVoiceCount) return;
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
  if (slot >= kVoiceCount) return;
  auto& voice = voices_[slot];
  if (!voice.active) return;
  if (hz < 0.0f) hz = 0.0f;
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

float MalmAuroraEngine::updateEnvelope(Voice& voice, float sampleRate) {
  switch (voice.stage) {
    case EnvStage::Idle:
      voice.envelope = 0.0f;
      voice.active = false;
      return 0.0f;
    case EnvStage::Attack: {
      const float attackSamples = voice.attackMs <= 0.0f ? 1.0f : (voice.attackMs * 0.001f * sampleRate);
      voice.envelope += 1.0f / attackSamples;
      if (voice.envelope >= 1.0f) {
        voice.envelope = 1.0f;
        voice.stage = EnvStage::Decay;
      }
      break;
    }
    case EnvStage::Decay: {
      const float decaySamples = voice.decayMs <= 0.0f ? 1.0f : (voice.decayMs * 0.001f * sampleRate);
      voice.envelope -= (1.0f - voice.sustainLevel) / decaySamples;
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
      const float releaseSamples = voice.releaseMs <= 0.0f ? 1.0f : (voice.releaseMs * 0.001f * sampleRate);
      const float releaseAlpha = expf(-1.0f / releaseSamples);
      voice.envelope *= releaseAlpha;
      if (voice.envelope <= 0.00005f) {
        voice.envelope = 0.0f;
        voice.stage = EnvStage::Idle;
        voice.active = false;
      }
      break;
    }
  }

  if (voice.envelope < 0.0f) {
    voice.envelope = 0.0f;
  }
  return voice.envelope;
}

float MalmAuroraEngine::renderOscWave(float phase, Waveform waveform, float pulseWidth, float noiseValue) const {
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
  (void)voiceIndex;

  const float glideTau = glideMs_ <= 0.5f ? 0.0f : (glideMs_ * 0.001f) / 4.0f;
  if (glideTau > 0.0f) {
    const float alpha = 1.0f - expf(-1.0f / (glideTau * sampleRate));
    voice.currentFreq += (voice.targetFreq - voice.currentFreq) * alpha;
  } else {
    voice.currentFreq = voice.targetFreq;
  }

  const float prevPhase = voice.phaseA;
  voice.phaseA = wrapUnitPhase(voice.phaseA + (voice.currentFreq / sampleRate));
  voice.phaseSub = wrapUnitPhase(voice.phaseSub + ((voice.currentFreq * 0.5f) / sampleRate));

  if (voice.waveform == Waveform::Noise && voice.phaseA < prevPhase) {
    voice.noiseValueA = stepNoise(voice.noiseStateA);
  }

  const float osc = renderOscWave(voice.phaseA, voice.waveform, voice.pulseWidth, voice.noiseValueA);
  float mix = osc;
  if (voice.waveform != Waveform::Noise && voice.waveform != Waveform::Off && subMix_ > 0.0f) {
    const float sub = phaseToSquare(voice.phaseSub, 0.5f);
    mix = (osc * 0.82f) + (sub * subMix_);
  }
  return mix * voice.envelope * voice.velocity * kVoiceMixScale;
}

float MalmAuroraEngine::processFilter(float inputSample, float sampleRate) {
  if (filterMode_ == 0) {
    filterIc1eq_ = snapSmall(filterIc1eq_);
    filterIc2eq_ = snapSmall(filterIc2eq_);
    return inputSample;
  }

  const float cutoffHz = 20.0f * powf((9000.0f / 20.0f), cutoffNorm_);
  const float alpha = clamp01(1.0f - expf((-2.0f * kPi * cutoffHz) / sampleRate));
  const float feedback = resonanceNorm_ * 0.92f;
  const float drivenInput = inputSample - (filterIc2eq_ * feedback);

  // Two cascaded one-pole stages with gentle band feedback. This is less exotic
  // than the earlier SVF-style path, but it is much harder to destabilize.
  filterIc1eq_ += alpha * (drivenInput - filterIc1eq_);
  const float high = drivenInput - filterIc1eq_;
  filterIc2eq_ += alpha * (high - filterIc2eq_);

  const float low = filterIc1eq_;
  const float band = filterIc2eq_;
  const float notch = low + high;

  filterIc1eq_ = snapSmall(filterIc1eq_);
  filterIc2eq_ = snapSmall(filterIc2eq_);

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
      return 0.5f * (low + high);
    case 6:
      return 0.5f * (band + low);
    case 7:
      return 0.5f * (band + high);
    default:
      return inputSample;
  }
}

void MalmAuroraEngine::renderAudioFrame(int16_t* left, int16_t* right) {
  float mix = 0.0f;
  uint8_t renderedVoices = 0;

  for (uint8_t voiceIndex = 0; voiceIndex < kVoiceCount; ++voiceIndex) {
    auto& voice = voices_[voiceIndex];
    if (!voice.active) {
      continue;
    }
    if (updateEnvelope(voice, kSampleRate) <= 0.0f && !voice.active) {
      continue;
    }
    mix += renderVoice(voice, voiceIndex, kSampleRate);
    ++renderedVoices;
  }

  if (renderedVoices > 1) {
    mix *= 1.0f / sqrtf(static_cast<float>(renderedVoices));
  }

  float out = processFilter(softClip(mix * drive_), kSampleRate) * masterGain_;
  if (out > 1.0f) out = 1.0f;
  if (out < -1.0f) out = -1.0f;

  const int16_t sample = static_cast<int16_t>(out * 32767.0f);
  *left = sample;
  *right = sample;
}

void MalmAuroraEngine::update() {}

#endif
