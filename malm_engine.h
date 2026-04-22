#pragma once

#include <Arduino.h>

#if defined(ARDUINO_ARCH_RP2040)

class MalmAuroraEngine {
 public:
  static constexpr uint8_t kVoiceCount = 6;

  struct DebugVoiceState {
    bool active = false;
    bool held = false;
    uint8_t note = 0;
    float currentFreq = 0.0f;
    float targetFreq = 0.0f;
    float envelope = 0.0f;
    float pulseWidth = 0.0f;
    const char* waveform = nullptr;
    const char* stage = nullptr;
  };

  struct DebugState {
    bool compatMode = false;
    const char* waveform = nullptr;
    float pulseWidth = 0.0f;
    float detuneCents = 0.0f;
    float glideMs = 0.0f;
    float cutoffNorm = 0.0f;
    float resonanceNorm = 0.0f;
    uint8_t filterMode = 0;
    float attackMs = 0.0f;
    float decayMs = 0.0f;
    float sustainLevel = 0.0f;
    float releaseMs = 0.0f;
    float drive = 0.0f;
    float masterGain = 0.0f;
    uint16_t compatCutoffWord = 0;
    float compatCutoffCurrent = 0.0f;
    float compatCutoffTarget = 0.0f;
    uint8_t compatResonanceNibble = 0;
    uint8_t compatVolumeNibble = 0;
    float compatVolumeCurrent = 0.0f;
    float compatVolumeTarget = 0.0f;
    uint8_t compatFilterRouteMask = 0;
    bool compatVoice3Off = false;
    uint16_t compatQueueDepth = 0;
    uint16_t compatQueueHighWater = 0;
    uint32_t compatDroppedEvents = 0;
    uint32_t compatLateEventCount = 0;
    float compatMaxLateCycles = 0.0f;
    uint16_t compatMaxEventsPerService = 0;
    float compatFilterCyclesSinceWrite = 0.0f;
    float compatVolumeCyclesSinceWrite = 0.0f;
    float compatPeakCutoffLag = 0.0f;
    float compatPeakVolumeLag = 0.0f;
    DebugVoiceState voices[kVoiceCount];
  };

  MalmAuroraEngine();

  void noteOn(uint8_t note, uint8_t velocity);
  void noteOff(uint8_t note);
  void allNotesOff();
  void triggerVoiceSlot(uint8_t slot, uint8_t note, uint8_t velocity);
  void releaseVoiceSlot(uint8_t slot);
  void silenceVoiceSlot(uint8_t slot);
  void setVoiceTargetFrequency(uint8_t slot, float hz);

  void setWaveMorph(float morph);
  void setPulseWidth(float pulseWidth);
  void setDetuneCents(float cents);
  void setSubMix(float mix);
  void setGlideMs(float ms);
  void setCutoffNormalized(float normalized);
  void setResonance(float normalized);
  void setFilterMode(uint8_t mode);
  void setAttackMs(float ms);
  void setDecayMs(float ms);
  void setSustain(float normalized);
  void setReleaseMs(float ms);
  void setDrive(float amount);
  void setMasterGain(float gain);
  void setCompatMode(bool enabled);
  void setSingleOscillatorMode(bool enabled);
  void setUnisonPhaseLockEnabled(bool enabled);
  void resetCompatVoices();
  void setCompatVoiceFrequency(uint8_t voice, float hz);
  void setCompatVoiceGate(uint8_t voice, bool gate);
  void setCompatVoiceWaveMorph(uint8_t voice, float morph);
  void setCompatVoicePulseWidth(uint8_t voice, float pulseWidth);
  void setCompatVoiceAdsr(uint8_t voice, float attackMs, float decayMs, float sustain, float releaseMs);
  void setCompatMasterLevel(float level);
  bool enqueueCompatSidEvent(uint16_t deltaCycles, uint8_t addr, uint8_t value);
  void getDebugState(DebugState& state) const;
  void renderAudioFrame(int16_t* left, int16_t* right);

  void update();

 private:
  enum class Waveform : uint8_t {
    Off = 0,
    Triangle = 1,
    Saw = 2,
    Square = 3,
    Noise = 4,
  };

  enum class EnvStage : uint8_t {
    Idle,
    Attack,
    Decay,
    Sustain,
    Release,
  };

  struct Voice {
    bool active = false;
    bool held = false;
    uint8_t note = 0;
    float velocity = 0.0f;
    float phaseA = 0.0f;
    float phaseB = 0.0f;
    float phaseSub = 0.0f;
    float currentFreq = 0.0f;
    float targetFreq = 0.0f;
    float envelope = 0.0f;
    Waveform waveform = Waveform::Square;
    float pulseWidth = 0.5f;
    float attackMs = 8.0f;
    float decayMs = 160.0f;
    float sustainLevel = 0.75f;
    float releaseMs = 220.0f;
    bool compatControlled = false;
    bool syncEnabled = false;
    bool ringEnabled = false;
    bool testEnabled = false;
    uint32_t noiseStateA = 0x13579BDFu;
    uint32_t noiseStateB = 0x2468ACE1u;
    float noiseValueA = 0.0f;
    float noiseValueB = 0.0f;
    EnvStage stage = EnvStage::Idle;
  };

  Voice voices_[kVoiceCount];
  Waveform waveform_ = Waveform::Square;
  float pulseWidth_ = 0.5f;
  float detuneCents_ = 6.0f;
  float subMix_ = 0.22f;
  float glideMs_ = 0.0f;
  float cutoffNorm_ = 0.85f;
  float resonanceNorm_ = 0.08f;
  uint8_t filterMode_ = 1;
  float attackMs_ = 8.0f;
  float decayMs_ = 160.0f;
  float sustainLevel_ = 0.75f;
  float releaseMs_ = 220.0f;
  float drive_ = 1.15f;
  float masterGain_ = 0.14f;
  float compatMasterLevel_ = 1.0f;
  bool compatMode_ = false;
  bool singleOscillatorMode_ = false;
  bool unisonPhaseLockEnabled_ = false;
  float filterIc1eq_ = 0.0f;
  float filterIc2eq_ = 0.0f;

  static float midiToFrequency(uint8_t note);
  static float clamp01(float value);
  static const char* waveformName(Waveform waveform);
  static const char* envStageName(EnvStage stage);
  static Waveform quantizeWaveform(float morph);
  static float stepNoise(uint32_t& state);

  Voice* allocateVoice(uint8_t note);
  void startVoice(Voice& voice, uint8_t note, uint8_t velocity);
  void releaseVoice(Voice& voice);
  float updateEnvelope(Voice& voice, float sampleRate);
  float renderVoice(Voice& voice, uint8_t voiceIndex, float sampleRate);
  float renderOscWave(float phase, Waveform waveform, float pulseWidth, float noiseValue) const;
  float processFilter(float inputSample, float sampleRate);
};

#else

#include <AudioStream.h>

class MalmAuroraEngine : public AudioStream {
 public:
  static constexpr uint8_t kVoiceCount = 6;

  struct DebugVoiceState {
    bool active = false;
    bool held = false;
    uint8_t note = 0;
    float currentFreq = 0.0f;
    float targetFreq = 0.0f;
    float envelope = 0.0f;
    float pulseWidth = 0.0f;
    const char* waveform = nullptr;
    const char* stage = nullptr;
  };

  struct DebugState {
    bool compatMode = false;
    const char* waveform = nullptr;
    float pulseWidth = 0.0f;
    float detuneCents = 0.0f;
    float glideMs = 0.0f;
    float cutoffNorm = 0.0f;
    float resonanceNorm = 0.0f;
    uint8_t filterMode = 0;
    float attackMs = 0.0f;
    float decayMs = 0.0f;
    float sustainLevel = 0.0f;
    float releaseMs = 0.0f;
    float drive = 0.0f;
    float masterGain = 0.0f;
    uint16_t compatCutoffWord = 0;
    float compatCutoffCurrent = 0.0f;
    float compatCutoffTarget = 0.0f;
    uint8_t compatResonanceNibble = 0;
    uint8_t compatVolumeNibble = 0;
    float compatVolumeCurrent = 0.0f;
    float compatVolumeTarget = 0.0f;
    uint8_t compatFilterRouteMask = 0;
    bool compatVoice3Off = false;
    uint16_t compatQueueDepth = 0;
    uint16_t compatQueueHighWater = 0;
    uint32_t compatDroppedEvents = 0;
    uint32_t compatLateEventCount = 0;
    float compatMaxLateCycles = 0.0f;
    uint16_t compatMaxEventsPerService = 0;
    float compatFilterCyclesSinceWrite = 0.0f;
    float compatVolumeCyclesSinceWrite = 0.0f;
    float compatPeakCutoffLag = 0.0f;
    float compatPeakVolumeLag = 0.0f;
    DebugVoiceState voices[kVoiceCount];
  };

  MalmAuroraEngine();

  void noteOn(uint8_t note, uint8_t velocity);
  void noteOff(uint8_t note);
  void allNotesOff();
  void triggerVoiceSlot(uint8_t slot, uint8_t note, uint8_t velocity);
  void releaseVoiceSlot(uint8_t slot);
  void silenceVoiceSlot(uint8_t slot);
  void setVoiceTargetFrequency(uint8_t slot, float hz);

  void setWaveMorph(float morph);
  void setPulseWidth(float pulseWidth);
  void setDetuneCents(float cents);
  void setSubMix(float mix);
  void setGlideMs(float ms);
  void setCutoffNormalized(float normalized);
  void setResonance(float normalized);
  void setFilterMode(uint8_t mode);
  void setAttackMs(float ms);
  void setDecayMs(float ms);
  void setSustain(float normalized);
  void setReleaseMs(float ms);
  void setDrive(float amount);
  void setMasterGain(float gain);
  void setCompatMode(bool enabled);
  void setSingleOscillatorMode(bool enabled);
  void setUnisonPhaseLockEnabled(bool enabled);
  void resetCompatVoices();
  void setCompatVoiceFrequency(uint8_t voice, float hz);
  void setCompatVoiceGate(uint8_t voice, bool gate);
  void setCompatVoiceWaveMorph(uint8_t voice, float morph);
  void setCompatVoicePulseWidth(uint8_t voice, float pulseWidth);
  void setCompatVoiceAdsr(uint8_t voice, float attackMs, float decayMs, float sustain, float releaseMs);
  void setCompatMasterLevel(float level);
  bool enqueueCompatSidEvent(uint16_t deltaCycles, uint8_t addr, uint8_t value);
  void getDebugState(DebugState& state) const;

  virtual void update() override;

 private:
  enum class Waveform : uint8_t {
    Off = 0,
    Triangle = 1,
    Saw = 2,
    Square = 3,
    Noise = 4,
  };

  enum class EnvStage : uint8_t {
    Idle,
    Attack,
    Decay,
    Sustain,
    Release,
  };

  struct Voice {
    bool active = false;
    bool held = false;
    uint8_t note = 0;
    float velocity = 0.0f;
    float phaseA = 0.0f;
    float phaseB = 0.0f;
    float phaseSub = 0.0f;
    float currentFreq = 0.0f;
    float targetFreq = 0.0f;
    float envelope = 0.0f;
    Waveform waveform = Waveform::Square;
    float pulseWidth = 0.5f;
    float attackMs = 8.0f;
    float decayMs = 160.0f;
    float sustainLevel = 0.75f;
    float releaseMs = 220.0f;
    bool compatControlled = false;
    bool syncEnabled = false;
    bool ringEnabled = false;
    bool testEnabled = false;
    uint32_t noiseStateA = 0x13579BDFu;
    uint32_t noiseStateB = 0x2468ACE1u;
    float noiseValueA = 0.0f;
    float noiseValueB = 0.0f;
    EnvStage stage = EnvStage::Idle;
  };

  static constexpr uint16_t kCompatQueueCapacity = 8192;
  static constexpr uint16_t kCompatStartQueueThreshold = 96;

  struct CompatSidEvent {
    uint16_t deltaCycles = 0;
    uint8_t addr = 0;
    uint8_t value = 0;
  };

  Voice voices_[kVoiceCount];
  audio_block_t* inputQueueArray_[1];
  CompatSidEvent compatQueue_[kCompatQueueCapacity];

  Waveform waveform_ = Waveform::Square;
  float pulseWidth_ = 0.5f;
  float detuneCents_ = 6.0f;
  float subMix_ = 0.22f;
  float glideMs_ = 0.0f;
  float cutoffNorm_ = 0.85f;
  float resonanceNorm_ = 0.08f;
  uint8_t filterMode_ = 1;
  float attackMs_ = 8.0f;
  float decayMs_ = 160.0f;
  float sustainLevel_ = 0.75f;
  float releaseMs_ = 220.0f;
  float drive_ = 1.15f;
  float masterGain_ = 0.38f;
  float compatMasterLevel_ = 1.0f;
  bool compatMode_ = false;
  bool singleOscillatorMode_ = false;
  bool unisonPhaseLockEnabled_ = false;
  uint16_t compatQueueHead_ = 0;
  uint16_t compatQueueTail_ = 0;
  uint16_t compatQueueCount_ = 0;
  uint16_t compatQueueHighWater_ = 0;
  uint32_t compatDroppedEvents_ = 0;
  uint32_t compatLateEventCount_ = 0;
  float compatMaxLateCycles_ = 0.0f;
  uint16_t compatMaxEventsPerService_ = 0;
  float compatFilterCyclesSinceWrite_ = 1000000.0f;
  float compatVolumeCyclesSinceWrite_ = 1000000.0f;
  float compatPeakCutoffLag_ = 0.0f;
  float compatPeakVolumeLag_ = 0.0f;
  bool compatPlaybackStarted_ = false;
  bool compatTimedEventValid_ = false;
  CompatSidEvent compatTimedEvent_;
  float compatCyclesUntilEvent_ = 0.0f;
  uint8_t compatSidRegisters_[0x19] = {0};
  bool compatSidGates_[3] = {false, false, false};
  uint16_t compatCutoffWord_ = 0;
  float compatCutoffCurrent_ = 0.0f;
  float compatCutoffTarget_ = 0.0f;
  bool compatCutoffInitialized_ = false;
  uint8_t compatResonanceNibble_ = 0;
  uint8_t compatVolumeNibble_ = 0;
  float compatVolumeCurrent_ = 0.0f;
  float compatVolumeTarget_ = 0.0f;
  uint8_t compatFilterRouteMask_ = 0;
  bool compatVoice3Off_ = false;
  float filterIc1eq_ = 0.0f;
  float filterIc2eq_ = 0.0f;

  static float midiToFrequency(uint8_t note);
  static float clamp01(float value);
  static float lerp(float a, float b, float t);
  static float sidFrequencyWordToHz(uint16_t word);
  static uint8_t mapSidFilterMode(uint8_t sidModeBits);
  static float mapCompatCutoffWordToNorm(uint16_t word);
  static float mapCompatVolumeNibble(uint8_t nibble);
  static const char* waveformName(Waveform waveform);
  static const char* envStageName(EnvStage stage);
  static Waveform quantizeWaveform(float morph);
  static Waveform sidControlToWaveform(uint8_t control);
  static float stepNoise(uint32_t& state);

  Voice* allocateVoice(uint8_t note);
  void startVoice(Voice& voice, uint8_t note, uint8_t velocity);
  void releaseVoice(Voice& voice);
  void clearCompatSidState();
  bool popCompatSidEvent(CompatSidEvent& event);
  void serviceCompatSidEvents(float cyclesStep);
  void applyCompatSidWrite(uint8_t addr, uint8_t value);
  void updateCompatSidVoice(uint8_t voiceIndex);
  void updateCompatSidFilter();
  float updateEnvelope(Voice& voice, float sampleRate);
  float renderVoice(Voice& voice, uint8_t voiceIndex, float sampleRate);
  float renderOscWave(float phase, Waveform waveform, float pulseWidth, float noiseValue) const;
  float processFilter(float inputSample, float sampleRate);
};

#endif
