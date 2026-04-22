#include "control_surface.h"
#include "malm_hardware.h"

#include <Wire.h>
#include <math.h>

namespace ControlSurface {
namespace {

struct PotSpec {
  uint8_t ch;
  bool reversed;
  float emaAlpha;
  uint16_t outMax;
  uint16_t deadband;
};

struct PotState {
  int32_t emaRaw = -1;
  uint16_t lastOut = 0xFFFF;
  uint16_t pendingOut = 0xFFFF;
  uint8_t pendingCount = 0;
};

struct PotDef {
  const char* name;
  uint8_t sigPin;
  PotSpec spec;
};

struct MuxSnapshot {
  uint16_t values[3][16];
};

constexpr int kMuxS0 = MUX_S0;
constexpr int kMuxS1 = MUX_S1;
constexpr int kMuxS2 = MUX_S2;
constexpr int kMuxS3 = MUX_S3;

constexpr int kMux0Sig = MUX0_SIG;
constexpr int kMux1Sig = MUX1_SIG;
constexpr int kMux2Sig = MUX2_SIG;

constexpr uint8_t kSdaPin = PIN_I2C_SDA;
constexpr uint8_t kSclPin = PIN_I2C_SCL;
constexpr uint8_t kIntPin = PIN_IO_INT_PCF8575;

constexpr uint16_t kMuxSettleUs = 50;
constexpr float kFastMoveAlpha = 0.55f;
constexpr uint16_t kMotionRawThreshold = 48;
constexpr uint8_t kStableConfirmScans = 2;

constexpr float kEmaCutoff = 0.25f;
constexpr float kEmaReso = 0.40f;
constexpr float kEmaPulseWidth = 0.25f;
constexpr float kEmaEnv = 0.40f;
constexpr float kEmaVolume = 0.20f;
constexpr float kLfoEma = 0.22f;

constexpr float kVolumeMaxGain = 1.0f;
constexpr float kVolumeTaperK = 2.8f;

constexpr float kDetuneMaxCents = 15.0f;
constexpr uint16_t kDetuneCenterAdc = 2400;
constexpr uint16_t kDetuneCenterDeadRadius = 256;
constexpr float kDetuneSmoothAlpha = 0.20f;
constexpr uint16_t kDetuneRawDeadband = 100;
constexpr int16_t kDetuneDeadHyst = 24;

constexpr float kGlideMaxMs = 3000.0f;
constexpr float kGlideTaperK = 2.2f;
constexpr float kGlideOffThresholdNorm = 0.05f;

uint8_t g_pcfAddr = 0xFF;
PotState g_potStates[static_cast<size_t>(PotId::Count)];
PotReading g_potReadings[static_cast<size_t>(PotId::Count)];
float g_volumeGain = 0.0f;
float g_glideMs = 0.0f;
float g_detuneCents = 0.0f;
SwitchSnapshot g_switches = {false, 0xFFFF, "unknown", "unknown", "unknown", "unknown", "unknown", "unknown", "unknown"};

constexpr PotDef kPotDefs[] = {
    {"Cutoff",         kMux1Sig, {MUX1_FILTER_CUTOFF_CH,      MUX1_FILTER_CUTOFF_REVERSED,      kEmaCutoff,        2047, 30}},
    {"Resonance",      kMux2Sig, {MUX2_FILTER_RESONANCE_CH,   MUX2_FILTER_RESONANCE_REVERSED,   kEmaReso,            15,  1}},
    // Empirical board check: VCA sustain and VCO pulse width are swapped on this unit.
    {"Pulse Width",    kMux0Sig, {MUX0_VCA_SUSTAIN_CH,        MUX0_VCA_SUSTAIN_REVERSED,        kEmaPulseWidth,    4095, 50}},
    {"Detune",         kMux0Sig, {MUX0_VCO_DETUNE_CH,         MUX0_VCO_DETUNE_REVERSED,         kDetuneSmoothAlpha, 4095, kDetuneRawDeadband}},
    {"Volume",         kMux2Sig, {MUX2_VOLUME_CH,             MUX2_VOLUME_REVERSED,             kEmaVolume,        4095, 100}},
    {"VCA Release",    kMux1Sig, {MUX1_VCA_RELEASE_CH,        MUX1_VCA_RELEASE_REVERSED,        kEmaEnv,             15,  1}},
    {"VCA Sustain",    kMux0Sig, {MUX0_VCO_PULSE_WIDTH_CH,    MUX0_VCO_PULSE_WIDTH_REVERSED,    kEmaEnv,             15,  1}},
    {"VCA Decay",      kMux0Sig, {MUX0_VCA_DECAY_CH,          MUX0_VCA_DECAY_REVERSED,          kEmaEnv,             15,  1}},
    {"VCA Attack",     kMux0Sig, {MUX0_VCA_ATTACK_CH,         MUX0_VCA_ATTACK_REVERSED,         kEmaEnv,             15,  1}},
    {"Wave Preset",    kMux0Sig, {MUX0_VCO_WAVEFORM_CH,       MUX0_VCO_WAVEFORM_REVERSED,       0.20f,             4095, 16}},
    {"Filter Type",    kMux1Sig, {MUX1_FILTER_MODE_CH,        MUX1_FILTER_MODE_REVERSED,        0.30f,                7,  0}},
    {"Reverb",         kMux2Sig, {MUX2_REVERB_CH,             MUX2_REVERB_REVERSED,             kEmaVolume,        4095, 24}},
    {"Glide",          kMux2Sig, {MUX2_GLIDE_CH,              MUX2_GLIDE_REVERSED,              0.25f,             4095, 20}},
    {"Env Attack",     kMux1Sig, {MUX1_ENV_ATTACK_CH,         MUX1_ENV_ATTACK_REVERSED,         kEmaEnv,             15,  1}},
    {"Env Decay",      kMux1Sig, {MUX1_ENV_DECAY_CH,          MUX1_ENV_DECAY_REVERSED,          kEmaEnv,             15,  1}},
    {"Env Sustain",    kMux1Sig, {MUX1_ENV_SUSTAIN_CH,        MUX1_ENV_SUSTAIN_REVERSED,        kEmaEnv,             15,  1}},
    {"Arp Speed",      kMux0Sig, {MUX0_ARP_SPEED_CH,          MUX0_ARP_SPEED_REVERSED,          0.25f,              100,  0}},
    {"Arp Range",      kMux0Sig, {MUX0_ARP_RANGE_CH,          MUX0_ARP_RANGE_REVERSED,          0.25f,                3,  0}},
    {"Arp Type",       kMux0Sig, {MUX0_ARP_TYPE_CH,           MUX0_ARP_TYPE_REVERSED,           0.25f,                7,  0}},
    {"LFO2 Speed",     kMux2Sig, {MUX2_LFO2_SPEED_CH,         MUX2_LFO2_SPEED_REVERSED,         kLfoEma,           4095, 12}},
    {"LFO2 Delay",     kMux2Sig, {MUX2_LFO2_DELAY_CH,         MUX2_LFO2_DELAY_REVERSED,         kLfoEma,           4095, 12}},
    {"LFO2 Depth",     kMux2Sig, {MUX2_LFO2_DEPTH_CH,         MUX2_LFO2_DEPTH_REVERSED,         kLfoEma,           4095, 12}},
    {"LFO2 Wave",      kMux2Sig, {MUX2_LFO2_WAVEFORM_CH,      MUX2_LFO2_WAVEFORM_REVERSED,      kLfoEma,              4,  0}},
    {"LFO2 Target",    kMux1Sig, {MUX1_LFO2_TARGET_CH,        MUX1_LFO2_TARGET_REVERSED,        kLfoEma,              4,  0}},
    {"LFO1 Speed",     kMux1Sig, {MUX1_LFO1_SPEED_CH,         MUX1_LFO1_SPEED_REVERSED,         kLfoEma,           4095, 12}},
    {"LFO1 Delay",     kMux1Sig, {MUX1_LFO1_DELAY_CH,         MUX1_LFO1_DELAY_REVERSED,         kLfoEma,           4095, 12}},
    {"LFO1 Depth",     kMux0Sig, {MUX0_LFO1_DEPTH_CH,         MUX0_LFO1_DEPTH_REVERSED,         kLfoEma,           4095, 12}},
    {"LFO1 Wave",      kMux0Sig, {MUX0_LFO1_WAVEFORM_CH,      MUX0_LFO1_WAVEFORM_REVERSED,      kLfoEma,              4,  0}},
    {"LFO1 Target",    kMux0Sig, {MUX0_LFO1_TARGET_CH,        MUX0_LFO1_TARGET_REVERSED,        kLfoEma,              4,  0}},
    {"Table Filter",   kMux1Sig, {MUX1_TABLES_FILTER_CH,      MUX1_TABLES_FILTER_REVERSED,      0.25f,               10,  0}},
    {"Table Wave",     kMux1Sig, {MUX1_TABLES_WAVEFORM_CH,    MUX1_TABLES_WAVEFORM_REVERSED,    0.25f,                8,  0}},
    {"Table Pitch",    kMux2Sig, {MUX2_TABLES_PITCH_CH,       MUX2_TABLES_PITCH_REVERSED,       0.25f,                7,  0}},
    {"Table PW",       kMux1Sig, {MUX1_TABLES_PULSEWIDTH_CH,  MUX1_TABLES_PULSEWIDTH_REVERSED,  0.25f,               10,  0}},
    {"Table Speed",    kMux2Sig, {MUX2_TABLES_SPEED_CH,       MUX2_TABLES_SPEED_REVERSED,       0.25f,              100,  0}},
};

float glideMsFromReading(const PotReading& reading) {
  const uint16_t offThreshold =
      static_cast<uint16_t>((kGlideOffThresholdNorm * 4095.0f) + 0.5f);
  if (reading.raw <= offThreshold) {
    return 0.0f;
  }

  float norm = static_cast<float>(reading.out) / 4095.0f;
  float adjusted = (norm - kGlideOffThresholdNorm) / (1.0f - kGlideOffThresholdNorm);
  adjusted = constrain(adjusted, 0.0f, 1.0f);
  return kGlideMaxMs * powf(adjusted, kGlideTaperK);
}

static_assert(sizeof(kPotDefs) / sizeof(kPotDefs[0]) == static_cast<size_t>(PotId::Count),
              "Pot definition count must match PotId::Count");

inline size_t indexOf(PotId id) {
  return static_cast<size_t>(id);
}

inline void writeMuxPin(uint8_t pin, uint8_t value) {
#if defined(CORE_TEENSY)
  digitalWriteFast(pin, value);
#else
  digitalWrite(pin, value);
#endif
}

void configureAnalogFrontend() {
  analogReadResolution(12);
#if defined(CORE_TEENSY)
  analogReadAveraging(16);
#endif
}

void beginControlI2C() {
#if defined(ARDUINO_ARCH_RP2040)
  Wire.setSDA(kSdaPin);
  Wire.setSCL(kSclPin);
#endif
  Wire.begin();
  Wire.setClock(400000);
}

uint16_t map12bitTo(uint16_t value, uint16_t maxOut) {
  if (maxOut == 0) {
    return 0;
  }
  return static_cast<uint16_t>(((static_cast<uint32_t>(value) * maxOut) + 2047U) / 4095U);
}

void muxSelect(uint8_t ch) {
  writeMuxPin(kMuxS0, (ch >> 0) & 1U);
  writeMuxPin(kMuxS1, (ch >> 1) & 1U);
  writeMuxPin(kMuxS2, (ch >> 2) & 1U);
  writeMuxPin(kMuxS3, (ch >> 3) & 1U);
}

uint16_t readMuxStable(int sigPin, uint8_t ch) {
  muxSelect(ch);
  delayMicroseconds(kMuxSettleUs);
  (void)analogRead(sigPin);
  delayMicroseconds(8);
  return analogRead(sigPin);
}

void captureMuxSnapshot(MuxSnapshot& snapshot) {
  for (uint8_t ch = 0; ch < 16; ++ch) {
    muxSelect(ch);
    delayMicroseconds(kMuxSettleUs);

    (void)analogRead(kMux0Sig);
    (void)analogRead(kMux1Sig);
    (void)analogRead(kMux2Sig);
    delayMicroseconds(8);

    snapshot.values[0][ch] = analogRead(kMux0Sig);
    snapshot.values[1][ch] = analogRead(kMux1Sig);
    snapshot.values[2][ch] = analogRead(kMux2Sig);
  }
}

uint16_t rawFromSnapshot(const PotDef& def, const MuxSnapshot& snapshot) {
  uint8_t muxIndex = 0;
  if (def.sigPin == kMux1Sig) {
    muxIndex = 1;
  } else if (def.sigPin == kMux2Sig) {
    muxIndex = 2;
  }
  return snapshot.values[muxIndex][def.spec.ch & 0x0Fu];
}

PotReading readPotBaseline(const PotDef& def, PotState& state) {
  uint16_t raw = readMuxStable(def.sigPin, def.spec.ch);
  if (def.spec.reversed) {
    raw = 4095U - raw;
  }

  state.emaRaw = raw;
  const uint16_t out = map12bitTo(raw, def.spec.outMax);
  state.lastOut = out;
  state.pendingOut = out;
  state.pendingCount = 0;
  return {false, out, raw, raw};
}

PotReading readPotFiltered(const PotDef& def, PotState& state, uint16_t raw) {
  if (def.spec.reversed) {
    raw = 4095U - raw;
  }

  const int32_t previousEma = state.emaRaw < 0 ? raw : state.emaRaw;
  const uint16_t rawDelta = raw > previousEma ? static_cast<uint16_t>(raw - previousEma)
                                              : static_cast<uint16_t>(previousEma - raw);
  const bool moving = rawDelta >= kMotionRawThreshold;
  const float alpha = moving ? kFastMoveAlpha : def.spec.emaAlpha;

  if (state.emaRaw < 0) {
    state.emaRaw = raw;
  } else {
    const float filtered = static_cast<float>(state.emaRaw) +
                           ((static_cast<float>(raw) - static_cast<float>(state.emaRaw)) * alpha);
    state.emaRaw = static_cast<int32_t>(filtered + (filtered >= 0.0f ? 0.5f : -0.5f));
  }

  const uint16_t ema = static_cast<uint16_t>(constrain(state.emaRaw, 0, 4095));
  const uint16_t candidateOut = map12bitTo(ema, def.spec.outMax);
  uint16_t out = candidateOut;
  bool changed = false;

  if (state.lastOut == 0xFFFF) {
    changed = true;
    state.lastOut = candidateOut;
    state.pendingOut = candidateOut;
    state.pendingCount = 0;
  } else {
    uint16_t baseThreshold = def.spec.deadband;
    if (baseThreshold == 0) {
      baseThreshold = def.spec.outMax <= 100 ? 3 : 1;
    }
    const uint16_t threshold = moving ? max<uint16_t>(1, baseThreshold / 4) : baseThreshold;
    const uint16_t delta = candidateOut > state.lastOut ? (candidateOut - state.lastOut)
                                                        : (state.lastOut - candidateOut);
    if (delta >= threshold) {
      if (moving) {
        changed = true;
        state.lastOut = candidateOut;
        state.pendingOut = candidateOut;
        state.pendingCount = 0;
      } else {
        if (state.pendingOut != candidateOut) {
          state.pendingOut = candidateOut;
          state.pendingCount = 1;
        } else if (state.pendingCount < 0xFF) {
          ++state.pendingCount;
        }

        if (state.pendingCount >= kStableConfirmScans) {
          changed = true;
          state.lastOut = candidateOut;
          state.pendingCount = 0;
        } else {
          out = state.lastOut;
        }
      }
    } else {
      state.pendingOut = state.lastOut;
      state.pendingCount = 0;
      out = state.lastOut;
    }
  }

  return {changed, out, raw, ema};
}

bool probeAddr(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void pcfInit() {
  for (uint8_t addr = 0x20; addr <= 0x27; ++addr) {
    if (probeAddr(addr)) {
      g_pcfAddr = addr;
      return;
    }
  }

  for (uint8_t addr = 0x38; addr <= 0x3F; ++addr) {
    if (probeAddr(addr)) {
      g_pcfAddr = addr;
      return;
    }
  }
}

uint16_t pcfRead16(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0xFF);
  Wire.write(0xFF);
  Wire.endTransmission();

  Wire.requestFrom(static_cast<int>(addr), 2);
  if (Wire.available() >= 2) {
    const uint8_t lo = Wire.read();
    const uint8_t hi = Wire.read();
    return static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
  }
  return 0xFFFF;
}

uint8_t pinState(uint16_t val, uint8_t pin) {
  if (pin <= 7) {
    return (val >> pin) & 0x01U;
  }
  if (pin >= 10 && pin <= 17) {
    return (val >> (pin - 2)) & 0x01U;
  }
  return 1;
}

const char* decodeEnv(uint16_t val) {
  const uint8_t p6 = pinState(val, 6);
  const uint8_t p7 = pinState(val, 7);
  if (p6 == 1 && p7 == 0) return "off";
  if (p6 == 1 && p7 == 1) return "pitch";
  if (p6 == 0 && p7 == 1) return "filter";
  return "invalid";
}

const char* decodeSid(uint16_t val) {
  const uint8_t p2 = pinState(val, 2);
  const uint8_t p3 = pinState(val, 3);

  // Empirical board check: the physical 6581/8580 switch positions are inverted on this unit.
  if (p2 == 1 && p3 == 0) return "8580";
  if (p2 == 0 && p3 == 1) return "6581";
  if (p2 == 1 && p3 == 1) return "8580";
  return "invalid";
}

const char* decodePoly(uint16_t val) {
  const uint8_t p14 = pinState(val, 14);
  const uint8_t p15 = pinState(val, 15);
  if (p14 == 0 && p15 == 1) return "unison";
  if (p14 == 1 && p15 == 1) return "arp";
  if (p14 == 1 && p15 == 0) return "poly";
  return "invalid";
}

const char* decodeArp(uint16_t val) {
  const uint8_t p16 = pinState(val, 16);
  const uint8_t p17 = pinState(val, 17);
  if (p16 == 0 && p17 == 1) return "hold";
  if (p16 == 1 && p17 == 1) return "sync";
  if (p16 == 1 && p17 == 0) return "single";
  return "invalid";
}

const char* decodeChorus(uint16_t val) {
  const uint8_t p4 = pinState(val, 4);
  const uint8_t p5 = pinState(val, 5);
  if (p4 == 1 && p5 == 0) return "off";
  if (p4 == 1 && p5 == 1) return "on";
  if (p4 == 0 && p5 == 1) return "echo";
  return "invalid";
}

const char* decodeLfo1(uint16_t val) {
  const uint8_t p10 = pinState(val, 10);
  const uint8_t p11 = pinState(val, 11);
  if (p10 == 0 && p11 == 1) return "on";
  if (p10 == 1 && p11 == 1) return "sync";
  if (p10 == 1 && p11 == 0) return "off";
  return "invalid";
}

const char* decodeLfo2(uint16_t val) {
  const uint8_t p12 = pinState(val, 12);
  const uint8_t p13 = pinState(val, 13);
  if (p12 == 0 && p13 == 1) return "on";
  if (p12 == 1 && p13 == 1) return "sync";
  if (p12 == 1 && p13 == 0) return "off";
  return "invalid";
}

void updateSwitchSnapshot() {
  if (g_pcfAddr == 0xFF) {
    g_switches.available = false;
    g_switches.rawBits = 0xFFFF;
    g_switches.sidChip = "not-found";
    g_switches.polyphony = "not-found";
    g_switches.arpeggiator = "not-found";
    g_switches.envelope = "not-found";
    g_switches.chorus = "not-found";
    g_switches.lfo1 = "not-found";
    g_switches.lfo2 = "not-found";
    return;
  }

  const uint16_t bits = pcfRead16(g_pcfAddr);
  g_switches.available = true;
  g_switches.rawBits = bits;
  g_switches.sidChip = decodeSid(bits);
  g_switches.polyphony = decodePoly(bits);
  g_switches.arpeggiator = decodeArp(bits);
  g_switches.envelope = decodeEnv(bits);
  g_switches.chorus = decodeChorus(bits);
  g_switches.lfo1 = decodeLfo1(bits);
  g_switches.lfo2 = decodeLfo2(bits);
}

}  // namespace

bool begin() {
  configureAnalogFrontend();

  pinMode(kMuxS0, OUTPUT);
  pinMode(kMuxS1, OUTPUT);
  pinMode(kMuxS2, OUTPUT);
  pinMode(kMuxS3, OUTPUT);
  pinMode(kMux0Sig, INPUT);
  pinMode(kMux1Sig, INPUT);
  pinMode(kMux2Sig, INPUT);
  pinMode(kIntPin, INPUT_PULLUP);

  writeMuxPin(kMuxS0, LOW);
  writeMuxPin(kMuxS1, LOW);
  writeMuxPin(kMuxS2, LOW);
  writeMuxPin(kMuxS3, LOW);

  beginControlI2C();
  pcfInit();

  update();
  return g_pcfAddr != 0xFF;
}

void update() {
  MuxSnapshot snapshot = {};
  captureMuxSnapshot(snapshot);
  for (size_t i = 0; i < static_cast<size_t>(PotId::Count); ++i) {
    g_potReadings[i] = readPotFiltered(
        kPotDefs[i],
        g_potStates[i],
        rawFromSnapshot(kPotDefs[i], snapshot));
  }

  const float norm = static_cast<float>(g_potReadings[indexOf(PotId::Volume)].out) / 4095.0f;
  g_volumeGain = kVolumeMaxGain * powf(constrain(norm, 0.0f, 1.0f), kVolumeTaperK);
  g_glideMs = glideMsFromReading(g_potReadings[indexOf(PotId::Glide)]);
  updateSwitchSnapshot();
}

void updateSwitchesOnly() {
  updateSwitchSnapshot();
}

void rebasePots() {
  for (size_t i = 0; i < static_cast<size_t>(PotId::Count); ++i) {
    g_potReadings[i] = readPotBaseline(kPotDefs[i], g_potStates[i]);
  }

  const float norm = static_cast<float>(g_potReadings[indexOf(PotId::Volume)].out) / 4095.0f;
  g_volumeGain = kVolumeMaxGain * powf(constrain(norm, 0.0f, 1.0f), kVolumeTaperK);
  g_glideMs = glideMsFromReading(g_potReadings[indexOf(PotId::Glide)]);
}

const PotReading& pot(PotId id) {
  return g_potReadings[indexOf(id)];
}

const char* potName(PotId id) {
  return kPotDefs[indexOf(id)].name;
}

float normalized(PotId id) {
  const size_t idx = indexOf(id);
  const uint16_t outMax = kPotDefs[idx].spec.outMax;
  if (outMax == 0) {
    return 0.0f;
  }
  return static_cast<float>(g_potReadings[idx].out) / static_cast<float>(outMax);
}

float volumeGain() {
  return g_volumeGain;
}

float glideMs() {
  return g_glideMs;
}

float detuneCents() {
  return g_detuneCents;
}

const SwitchSnapshot& switches() {
  return g_switches;
}

}  // namespace ControlSurface
