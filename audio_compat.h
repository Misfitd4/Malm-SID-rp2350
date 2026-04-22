#pragma once

#include <Arduino.h>

#if defined(ARDUINO_ARCH_RP2040)

#ifndef AUDIO_BLOCK_SAMPLES
#define AUDIO_BLOCK_SAMPLES 128
#endif

#ifndef digitalWriteFast
#define digitalWriteFast(pin, value) digitalWrite((pin), (value))
#endif

class AudioAmplifier {
 public:
  void gain(float value) { gain_ = value; }

 private:
  float gain_ = 1.0f;
};

class AudioEffectChorus {
 public:
  template <typename DelayBuffer>
  void begin(DelayBuffer*, int, uint8_t voices) {
    voices_ = voices;
  }

  void voices(uint8_t voices) { voices_ = voices; }

 private:
  uint8_t voices_ = 0;
};

class AudioEffectFreeverbStereo {
 public:
  void roomsize(float room) { room_ = room; }
  void damping(float damping) { damping_ = damping; }

 private:
  float room_ = 0.0f;
  float damping_ = 0.0f;
};

class AudioMixer4 {
 public:
  void gain(uint8_t index, float value) {
    if (index < 4) {
      gains_[index] = value;
    }
  }

 private:
  float gains_[4] = {0.0f, 0.0f, 0.0f, 0.0f};
};

class AudioEffectDelay {
 public:
  void disable(uint8_t) {}
  void delay(uint8_t, float delayMs) { delayMs_ = delayMs; }

 private:
  float delayMs_ = 0.0f;
};

class AudioOutputI2S {};

class AudioConnection {
 public:
  template <typename... Args>
  AudioConnection(Args&&...) {}
};

inline void AudioMemory(int) {}
inline float AudioProcessorUsage() { return 0.0f; }
inline float AudioProcessorUsageMax() { return 0.0f; }
inline void AudioProcessorUsageMaxReset() {}
inline int AudioMemoryUsage() { return 0; }
inline int AudioMemoryUsageMax() { return 0; }
inline void AudioMemoryUsageMaxReset() {}

#else

#include <Audio.h>

#endif
