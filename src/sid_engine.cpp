#include "sid_engine.h"

#include <math.h>
#include <stddef.h>
#include <climits>

#if defined(ARDUINO)
#include <Arduino.h>
#endif

#include "reSID16/sid.h"
#include "reSID16/siddefs.h"
#include "reSID_LUT.h"

extern "C" {
#include "exodecr.h"
}

#ifndef SID_LEFT_IS_6581
#define SID_LEFT_IS_6581 0
#endif

#ifndef SID_RIGHT_IS_6581
#define SID_RIGHT_IS_6581 0
#endif

namespace {

constexpr double kC64ClockHz = 985248.0;
constexpr uint8_t kAttackDecay = 0x11;      // Attack 1, Decay 1
constexpr uint8_t kReleaseRate = 0x04;      // Release rate
constexpr uint8_t kDefaultSustain = 0x0f;   // Sustained level (max)
constexpr uint8_t kWaveformSaw = 0x20;      // Sawtooth waveform bit
// Default master output level (tweak via sid_engine_set_master_volume()).
constexpr float kDefaultMasterVolume = 1.25f;
static float g_master_volume = kDefaultMasterVolume;
static bool g_soft_clip_enabled = true;
static float g_soft_clip_knee = 24576.0f;
static float g_highpass_coeff = 0.995f;
static float g_stereo_blend = 0.2f;
static uint8_t g_waveform_control = kWaveformSaw;
static uint16_t g_pulse_width = 0x0800;
static uint8_t g_attack_nibble = 0x1;
static uint8_t g_decay_nibble = 0x1;
static uint8_t g_sustain_nibble = kDefaultSustain;
static uint8_t g_release_nibble = kReleaseRate;
static uint16_t g_filter_cutoff = 0;
static uint8_t g_filter_resonance = 0;
static uint8_t g_filter_mode = 0;

struct VoiceState {
    bool active;
    uint8_t note;
    uint8_t velocity;
    uint32_t generation;
};

bool g_tables_ready = false;
SID16 *g_sids[2] = { nullptr, nullptr };
VoiceState g_voices[3] = {};
uint32_t g_voice_generation = 0;
double g_cycles_per_sample = 0.0;
double g_cycle_residual = 0.0;
uint32_t g_sample_rate_hz = 0;
chip_model g_channel_model[2] = {
    SID_LEFT_IS_6581 ? MOS6581 : MOS8580,
    SID_RIGHT_IS_6581 ? MOS6581 : MOS8580
};
bool g_split_channels = false;

struct TimedEvent {
    uint8_t chip_mask;
    uint8_t addr;
    uint8_t value;
    uint32_t delta;
};

constexpr size_t kEventQueueSize = 8192;
TimedEvent g_event_queue[kEventQueueSize];
size_t g_event_head = 0;
size_t g_event_tail = 0;
uint32_t g_cycles_to_next_event = UINT32_MAX;
uint32_t g_event_drop_count = 0;

inline size_t advance_index(size_t idx) { return (idx + 1) % kEventQueueSize; }
inline bool event_queue_empty() { return g_event_head == g_event_tail; }

#if defined(ARDUINO)
inline uint32_t sid_irq_save() {
    uint32_t primask;
    __asm volatile("MRS %0, primask" : "=r"(primask));
    __asm volatile("cpsid i");
    return primask;
}

inline void sid_irq_restore(uint32_t primask) {
    if ((primask & 1u) == 0u) {
        __asm volatile("cpsie i");
    }
}
#else
inline uint32_t sid_irq_save() { return 0; }
inline void sid_irq_restore(uint32_t) {}
#endif

inline uint32_t queue_depth_unsafe() {
    if (g_event_tail >= g_event_head) {
        return static_cast<uint32_t>(g_event_tail - g_event_head);
    }
    return static_cast<uint32_t>(kEventQueueSize - g_event_head + g_event_tail);
}

void drop_oldest_event() {
    if (event_queue_empty()) return;
    TimedEvent dropped = g_event_queue[g_event_head];
    size_t next = advance_index(g_event_head);
    g_event_drop_count++;
    if (next != g_event_tail) {
        g_event_queue[next].delta += dropped.delta;
        g_event_head = next;
        g_cycles_to_next_event = g_event_queue[g_event_head].delta;
    } else {
        g_event_head = next;
        g_cycles_to_next_event = UINT32_MAX;
    }
}

void apply_event(const TimedEvent &ev) {
    uint8_t mask = ev.chip_mask & 0x3u;
    if (!mask) {
        return;
    }
    if ((mask & 0x1u) && g_sids[0]) {
        g_sids[0]->write(ev.addr & 0x1fu, ev.value);
    }
    if ((mask & 0x2u) && g_sids[1]) {
        g_sids[1]->write(ev.addr & 0x1fu, ev.value);
    }
}

bool pop_event(TimedEvent *out) {
    if (event_queue_empty()) return false;
    *out = g_event_queue[g_event_head];
    g_event_head = advance_index(g_event_head);
    if (event_queue_empty()) {
        g_cycles_to_next_event = UINT32_MAX;
    } else {
        g_cycles_to_next_event = g_event_queue[g_event_head].delta;
    }
    return true;
}

void apply_zero_delta_events() {
    while (!event_queue_empty() && g_event_queue[g_event_head].delta == 0) {
        TimedEvent ev;
        pop_event(&ev);
        apply_event(ev);
    }
}

uint16_t frequency_hz_to_sid(float note_frequency);

uint16_t midi_note_to_sid(uint8_t midi_note) {
    const float note_frequency =
        440.0f * powf(2.0f, (static_cast<int>(midi_note) - 69) / 12.0f);
    return frequency_hz_to_sid(note_frequency);
}

uint16_t frequency_hz_to_sid(float note_frequency) {
    double sid_value = (note_frequency * 16777216.0) / kC64ClockHz;
    if (sid_value < 0.0) {
        sid_value = 0.0;
    } else if (sid_value > 65535.0) {
        sid_value = 65535.0;
    }
    return static_cast<uint16_t>(sid_value + 0.5);
}

uint8_t velocity_to_sustain(uint8_t velocity) {
    if (!velocity) {
        return 0;
    }
    uint32_t scaled = static_cast<uint32_t>(velocity) * 15u + 63u;
    scaled /= 127u;
    if (scaled > 15u) {
        scaled = 15u;
    }
    return static_cast<uint8_t>(scaled);
}

void configure_voice_defaults(SID16 *sid, int voice_index) {
    const uint8_t base = static_cast<uint8_t>(voice_index * 7);
    sid->write(base + 0, 0);                           // Frequency low
    sid->write(base + 1, 0);                           // Frequency high
    sid->write(base + 2, g_pulse_width & 0xff);        // Pulse width low
    sid->write(base + 3, (g_pulse_width >> 8) & 0x0f); // Pulse width high
    sid->write(base + 4, g_waveform_control);          // Waveform, gate off
    sid->write(base + 5, (g_attack_nibble << 4) | g_decay_nibble);
    sid->write(base + 6, (g_sustain_nibble << 4) | g_release_nibble);
}

inline uint8_t current_control_bits(bool gate_on) {
    return static_cast<uint8_t>((g_waveform_control & 0xfeu) | (gate_on ? 0x01u : 0x00u));
}

void apply_filter_config(SID16 *sid) {
    const uint16_t cutoff = g_filter_cutoff > 2047u ? 2047u : g_filter_cutoff;
    const uint8_t route_mask = g_filter_mode == 0 ? 0x00u : 0x07u;
    sid->write(0x15, cutoff & 0x07u);
    sid->write(0x16, (cutoff >> 3) & 0xffu);
    sid->write(0x17, static_cast<uint8_t>(((g_filter_resonance & 0x0fu) << 4) | route_mask));
    sid->write(0x18, static_cast<uint8_t>(((g_filter_mode & 0x07u) << 4) | 0x0fu));
}

void apply_voice_config(SID16 *sid, int voice_index) {
    const uint8_t base = static_cast<uint8_t>(voice_index * 7);
    sid->write(base + 2, g_pulse_width & 0xffu);
    sid->write(base + 3, (g_pulse_width >> 8) & 0x0fu);
    sid->write(base + 5, (g_attack_nibble << 4) | g_decay_nibble);
    sid->write(base + 6, (g_sustain_nibble << 4) | g_release_nibble);
    sid->write(base + 4, current_control_bits(g_voices[voice_index].active));
}

void apply_global_patch_state() {
    for (int ch = 0; ch < 2; ++ch) {
        SID16 *sid = g_sids[ch];
        if (!sid) {
            continue;
        }
        for (int voice = 0; voice < 3; ++voice) {
            apply_voice_config(sid, voice);
        }
        apply_filter_config(sid);
    }
}

int find_voice_for_note(uint8_t midi_note) {
    for (int i = 0; i < 3; ++i) {
        if (g_voices[i].active && g_voices[i].note == midi_note) {
            return i;
        }
    }
    return -1;
}

int allocate_voice_slot() {
    int candidate = -1;
    for (int i = 0; i < 3; ++i) {
        if (!g_voices[i].active) {
            candidate = i;
            break;
        }
    }
    if (candidate >= 0) {
        return candidate;
    }
    uint32_t oldest_generation = g_voices[0].generation;
    candidate = 0;
    for (int i = 1; i < 3; ++i) {
        if (g_voices[i].generation < oldest_generation) {
            oldest_generation = g_voices[i].generation;
            candidate = i;
        }
    }
    return candidate;
}

void ensure_engine_initialised(uint32_t sample_rate_hz) {
    if (!g_tables_ready) {
        exo_decrunch(reinterpret_cast<const char *>(&reSID_LUTs_exo[reSID_LUTs_exo_size]),
                     reinterpret_cast<char *>(&reSID_LUTs[32768]));
        g_tables_ready = true;
    }

    for (int ch = 0; ch < 2; ++ch) {
        if (!g_sids[ch]) {
            g_sids[ch] = new SID16();
        }
    }

    g_sample_rate_hz = sample_rate_hz ? sample_rate_hz : 44100u;
    g_cycles_per_sample = kC64ClockHz / static_cast<double>(g_sample_rate_hz);
    g_cycle_residual = 0.0;

    for (int ch = 0; ch < 2; ++ch) {
        SID16 *sid = g_sids[ch];
        sid->set_chip_model(g_channel_model[ch]);
        sid->reset();
        sid->enable_filter(true);
        sid->enable_external_filter(true);
        sid->set_sampling_parameters(static_cast<float>(kC64ClockHz),
                                     SAMPLE_INTERPOLATE,
                                     static_cast<float>(g_sample_rate_hz));

        for (int voice = 0; voice < 3; ++voice) {
            configure_voice_defaults(sid, voice);
        }

        apply_filter_config(sid);
    }

    for (int i = 0; i < 3; ++i) {
        g_voices[i] = {};
    }
}

}  // namespace

void sid_engine_init(uint32_t sample_rate_hz) {
    ensure_engine_initialised(sample_rate_hz);
}

void sid_engine_note_on(uint8_t midi_note, uint8_t velocity) {
    int voice = find_voice_for_note(midi_note);
    if (voice < 0) {
        voice = allocate_voice_slot();
    }

    sid_engine_trigger_voice(static_cast<uint8_t>(voice), midi_note, velocity);
}

void sid_engine_trigger_voice(uint8_t voice, uint8_t midi_note, uint8_t velocity) {
    if (voice >= 3) {
        return;
    }

    VoiceState &state = g_voices[voice];
    state.active = true;
    state.note = midi_note;
    state.velocity = velocity;
    state.generation = ++g_voice_generation;

    const uint16_t sid_freq = midi_note_to_sid(midi_note);
    const uint8_t base = static_cast<uint8_t>(voice * 7);

    for (SID16 *sid : g_sids) {
        if (!sid) continue;

        sid->write(base + 4, 0x08);  // TEST bit
        sid->write(base + 4, 0x00);

        sid->write(base + 0, sid_freq & 0xff);
        sid->write(base + 1, sid_freq >> 8);
        sid->write(base + 2, g_pulse_width & 0xffu);
        sid->write(base + 3, (g_pulse_width >> 8) & 0x0fu);
        sid->write(base + 5, (g_attack_nibble << 4) | g_decay_nibble);
        sid->write(base + 6, (g_sustain_nibble << 4) | g_release_nibble);
        sid->write(base + 4, current_control_bits(true));
    }
}

void sid_engine_note_off(uint8_t midi_note) {
    int voice = find_voice_for_note(midi_note);
    if (voice < 0) {
        return;
    }

    sid_engine_release_voice(static_cast<uint8_t>(voice));
}

void sid_engine_release_voice(uint8_t voice) {
    if (voice >= 3) {
        return;
    }

    VoiceState &state = g_voices[voice];
    const uint8_t base = static_cast<uint8_t>(voice * 7);
    for (SID16 *sid : g_sids) {
        if (!sid) continue;
        sid->write(base + 4, current_control_bits(false));  // Clear gate, keep waveform
    }
    state.active = false;
}

void sid_engine_silence_voice(uint8_t voice) {
    if (voice >= 3) {
        return;
    }

    VoiceState &state = g_voices[voice];
    state.active = false;
    state.note = 0;
    state.velocity = 0;
    const uint8_t base = static_cast<uint8_t>(voice * 7);
    for (SID16 *sid : g_sids) {
        if (!sid) continue;
        sid->write(base + 4, g_waveform_control & 0xfeu);
        sid->write(base + 0, 0x00u);
        sid->write(base + 1, 0x00u);
    }
}

void sid_engine_set_voice_frequency_hz(uint8_t voice, float frequency_hz) {
    if (voice >= 3) {
        return;
    }
    const uint16_t sid_freq = frequency_hz_to_sid(frequency_hz);
    const uint8_t base = static_cast<uint8_t>(voice * 7);
    for (SID16 *sid : g_sids) {
        if (!sid) continue;
        sid->write(base + 0, sid_freq & 0xffu);
        sid->write(base + 1, sid_freq >> 8);
    }
}

void sid_engine_render_frame(int16_t *left, int16_t *right) {
    if (!left || !right) {
        if (left) {
            *left = 0;
        }
        if (right) {
            *right = 0;
        }
        return;
    }

    g_cycle_residual += g_cycles_per_sample;
    int cycles = static_cast<int>(g_cycle_residual);
    g_cycle_residual -= cycles;
    if (cycles < 1) {
        cycles = 1;
        g_cycle_residual = 0.0;
    }

    apply_zero_delta_events();

    int cycles_remaining = cycles;
    while (cycles_remaining > 0) {
        uint32_t run = static_cast<uint32_t>(cycles_remaining);
        if (!event_queue_empty() && g_cycles_to_next_event != UINT32_MAX && g_cycles_to_next_event < run) {
            run = g_cycles_to_next_event;
        }

        for (int ch = 0; ch < 2; ++ch) {
            SID16 *sid = g_sids[ch];
            if (!sid) continue;
            sid->clock(run);
        }

        cycles_remaining -= static_cast<int>(run);

        if (!event_queue_empty() && g_cycles_to_next_event != UINT32_MAX) {
            if (g_cycles_to_next_event > run) {
                g_cycles_to_next_event -= run;
            } else {
                g_cycles_to_next_event -= run;
                TimedEvent ev;
                if (pop_event(&ev)) {
                    apply_event(ev);
                }
                apply_zero_delta_events();
            }
        }
    }

    int32_t samples[2] = {0, 0};
    for (int ch = 0; ch < 2; ++ch) {
        SID16 *sid = g_sids[ch];
        if (!sid) continue;
        samples[ch] = sid->output();
    }

    auto clamp16 = [](int32_t value) -> int16_t {
        if (value > 32767) return 32767;
        if (value < -32768) return -32768;
        return static_cast<int16_t>(value);
    };

    auto soft_clip = [](int32_t value) -> int32_t {
        if (!g_soft_clip_enabled) {
            return value;
        }
        int32_t knee = (int32_t) g_soft_clip_knee;
        if (knee < 0) knee = 0;
        if (knee > 32767) knee = 32767;
        if (value > knee) {
            int32_t excess = value - knee;
            value = knee + (excess >> 1);
            if (value > 32767) value = 32767;
        } else if (value < -knee) {
            int32_t excess = (-value) - knee;
            value = -(knee + (excess >> 1));
            if (value < -32768) value = -32768;
        }
        return value;
    };

    auto apply_gain = [](float value) -> int32_t {
        return static_cast<int32_t>(value * g_master_volume);
    };

    const float sid_gain = (g_sids[0] && g_sids[1]) ? 0.5f : 1.0f;
    float sid0 = samples[0] * sid_gain;
    float sid1 = samples[1] * sid_gain;

    float left_raw;
    float right_raw;
    if (g_split_channels && g_sids[1]) {
        float blend = g_stereo_blend;
        if (blend < 0.0f) blend = 0.0f;
        if (blend > 0.5f) blend = 0.5f;
        left_raw = (1.0f - blend) * sid0 + blend * sid1;
        right_raw = (1.0f - blend) * sid1 + blend * sid0;
    } else {
        float mono = sid0 + sid1;
        left_raw = mono;
        right_raw = mono;
    }

    static float hp_prev_in_l = 0.0f, hp_prev_out_l = 0.0f;
    static float hp_prev_in_r = 0.0f, hp_prev_out_r = 0.0f;
    const float hp_coeff = g_highpass_coeff;
    float l = left_raw;
    float y_l = hp_coeff * (hp_prev_out_l + left_raw - hp_prev_in_l);
    hp_prev_in_l = l;
    hp_prev_out_l = y_l;
    left_raw = y_l;
    float r = right_raw;
    float y_r = hp_coeff * (hp_prev_out_r + right_raw - hp_prev_in_r);
    hp_prev_in_r = r;
    hp_prev_out_r = y_r;
    right_raw = y_r;

    int32_t left_scaled = soft_clip(apply_gain(left_raw));
    int32_t right_scaled = soft_clip(apply_gain(right_raw));

    *left = clamp16(left_scaled);
    *right = clamp16(right_scaled);
}

void sid_engine_queue_event(uint8_t chip_mask, uint8_t addr, uint8_t value, uint32_t delta_cycles) {
    size_t next_tail = advance_index(g_event_tail);
    if (next_tail == g_event_head) {
        drop_oldest_event();
        next_tail = advance_index(g_event_tail);
    }

    g_event_queue[g_event_tail].chip_mask = chip_mask;
    g_event_queue[g_event_tail].addr = addr;
    g_event_queue[g_event_tail].value = value;
    g_event_queue[g_event_tail].delta = delta_cycles;
    g_event_tail = next_tail;

    if (g_cycles_to_next_event == UINT32_MAX) {
        g_cycles_to_next_event = g_event_queue[g_event_head].delta;
        apply_zero_delta_events();
    }
}

void sid_engine_set_channel_models(bool left_6581, bool right_6581) {
    chip_model new_models[2] = {
        left_6581 ? MOS6581 : MOS8580,
        right_6581 ? MOS6581 : MOS8580
    };

    if (new_models[0] == g_channel_model[0] &&
        new_models[1] == g_channel_model[1]) {
        return;
    }

    g_channel_model[0] = new_models[0];
    g_channel_model[1] = new_models[1];
    ensure_engine_initialised(g_sample_rate_hz ? g_sample_rate_hz : 44100u);
}

void sid_engine_set_model(bool use_6581) {
    sid_engine_set_channel_models(use_6581, use_6581);
}

bool sid_engine_is_6581(void) {
    return g_channel_model[0] == MOS6581 && g_channel_model[1] == MOS6581;
}

void sid_engine_set_split_channels(bool split) {
    g_split_channels = split;
}

bool sid_engine_get_split_channels(void) {
    return g_split_channels;
}

static float clamp_master_volume(float level) {
    if (level < 0.05f) return 0.05f;
    if (level > 4.0f) return 4.0f;
    return level;
}

static float clamp_soft_clip_knee(float knee) {
    if (knee < 0.0f) return 0.0f;
    if (knee > 32767.0f) return 32767.0f;
    return knee;
}

static float clamp_highpass_coeff(float coeff) {
    if (coeff < 0.90f) return 0.90f;
    if (coeff > 0.9999f) return 0.9999f;
    return coeff;
}

static float clamp_stereo_blend(float blend) {
    if (blend < 0.0f) return 0.0f;
    if (blend > 0.5f) return 0.5f;
    return blend;
}

void sid_engine_set_master_volume(float level) {
    g_master_volume = clamp_master_volume(level);
}

float sid_engine_get_master_volume(void) {
    return g_master_volume;
}

void sid_engine_set_soft_clip(bool enabled) {
    g_soft_clip_enabled = enabled;
}

bool sid_engine_get_soft_clip(void) {
    return g_soft_clip_enabled;
}

void sid_engine_set_soft_clip_knee(float knee) {
    g_soft_clip_knee = clamp_soft_clip_knee(knee);
}

float sid_engine_get_soft_clip_knee(void) {
    return g_soft_clip_knee;
}

void sid_engine_set_highpass_coeff(float coeff) {
    g_highpass_coeff = clamp_highpass_coeff(coeff);
}

float sid_engine_get_highpass_coeff(void) {
    return g_highpass_coeff;
}

void sid_engine_set_stereo_blend(float blend) {
    g_stereo_blend = clamp_stereo_blend(blend);
}

float sid_engine_get_stereo_blend(void) {
    return g_stereo_blend;
}

void sid_engine_set_waveform(uint8_t control_bits) {
    uint8_t waveform = control_bits & 0xf0u;
    if ((waveform & 0xf0u) == 0u) {
        waveform = kWaveformSaw;
    }
    g_waveform_control = waveform;
    apply_global_patch_state();
}

uint8_t sid_engine_get_waveform(void) {
    return g_waveform_control;
}

void sid_engine_set_pulse_width(uint16_t pulse_width) {
    if (pulse_width > 0x0fffu) {
        pulse_width = 0x0fffu;
    }
    g_pulse_width = pulse_width;
    apply_global_patch_state();
}

uint16_t sid_engine_get_pulse_width(void) {
    return g_pulse_width;
}

void sid_engine_set_adsr(uint8_t attack, uint8_t decay, uint8_t sustain, uint8_t release) {
    g_attack_nibble = attack & 0x0fu;
    g_decay_nibble = decay & 0x0fu;
    g_sustain_nibble = sustain & 0x0fu;
    g_release_nibble = release & 0x0fu;
    apply_global_patch_state();
}

void sid_engine_get_adsr(uint8_t *attack, uint8_t *decay, uint8_t *sustain, uint8_t *release) {
    if (attack) {
        *attack = g_attack_nibble;
    }
    if (decay) {
        *decay = g_decay_nibble;
    }
    if (sustain) {
        *sustain = g_sustain_nibble;
    }
    if (release) {
        *release = g_release_nibble;
    }
}

void sid_engine_set_filter(uint16_t cutoff, uint8_t resonance, uint8_t mode_bits) {
    g_filter_cutoff = cutoff > 2047u ? 2047u : cutoff;
    g_filter_resonance = resonance & 0x0fu;
    g_filter_mode = mode_bits & 0x07u;
    apply_global_patch_state();
}

void sid_engine_get_filter(uint16_t *cutoff, uint8_t *resonance, uint8_t *mode_bits) {
    if (cutoff) {
        *cutoff = g_filter_cutoff;
    }
    if (resonance) {
        *resonance = g_filter_resonance;
    }
    if (mode_bits) {
        *mode_bits = g_filter_mode;
    }
}

void sid_engine_all_notes_off(void) {
    for (int voice = 0; voice < 3; ++voice) {
        g_voices[voice].active = false;
    }
    apply_global_patch_state();
}

void sid_engine_get_monitor(sid_engine_monitor_t *out) {
    if (!out) {
        return;
    }

    for (int i = 0; i < 3; ++i) {
        out->voice_freq[i] = 0;
        out->voice_control[i] = 0;
        out->voice_envelope[i] = 0;
    }
    out->filter_cutoff = 0;
    out->filter_resonance = 0;
    out->filter_mode = 0;

    SID16 *sid = g_sids[0];
    if (!sid) {
        return;
    }

    SID16::State state = sid->read_state();
    for (int voice = 0; voice < 3; ++voice) {
        uint8_t base = static_cast<uint8_t>(voice * 7);
        uint16_t freq = (static_cast<uint16_t>(state.sid_register[base + 1]) << 8) |
                        static_cast<uint16_t>(state.sid_register[base + 0]);
        out->voice_freq[voice] = freq;
        out->voice_control[voice] = state.sid_register[base + 4];
        out->voice_envelope[voice] = state.envelope_counter[voice];
    }

    uint16_t cutoff = (static_cast<uint16_t>(state.sid_register[0x16] & 0x7Fu) << 3) |
                      static_cast<uint16_t>(state.sid_register[0x15] & 0x07u);
    out->filter_cutoff = cutoff;
    out->filter_resonance = (state.sid_register[0x17] >> 4) & 0x0Fu;
    out->filter_mode = (state.sid_register[0x18] >> 4) & 0x07u;
}

uint32_t sid_engine_get_queue_depth(void) {
    uint32_t save = sid_irq_save();
    uint32_t depth = queue_depth_unsafe();
    sid_irq_restore(save);
    return depth;
}

uint32_t sid_engine_get_dropped_event_count(void) {
    return g_event_drop_count;
}

void sid_engine_reset_queue_state(void) {
    g_event_head = 0;
    g_event_tail = 0;
    g_cycles_to_next_event = UINT32_MAX;
    g_event_drop_count = 0;
    g_cycle_residual = 0.0;
}

size_t sid_engine_peek_queue(sid_engine_queue_entry_t *out, size_t max_entries, uint32_t *cycles_to_next) {
    uint32_t save = sid_irq_save();
    size_t copied = 0;
    if (out && max_entries) {
        size_t idx = g_event_head;
        while (idx != g_event_tail && copied < max_entries) {
            const TimedEvent &src = g_event_queue[idx];
            out[copied].chip_mask = src.chip_mask;
            out[copied].addr = src.addr;
            out[copied].value = src.value;
            out[copied].delta = src.delta;
            copied++;
            idx = advance_index(idx);
        }
    }
    uint32_t next_cycles = g_cycles_to_next_event;
    sid_irq_restore(save);
    if (cycles_to_next) {
        *cycles_to_next = (next_cycles == UINT32_MAX) ? 0u : next_cycles;
    }
    return copied;
}

void sid_engine_get_queue_stats(sid_engine_queue_stats_t *stats) {
    if (!stats) {
        return;
    }
    uint32_t save = sid_irq_save();
    stats->depth = queue_depth_unsafe();
    stats->capacity = static_cast<uint32_t>(kEventQueueSize);
    stats->dropped = g_event_drop_count;
    stats->cycles_to_next = (g_cycles_to_next_event == UINT32_MAX) ? 0u : g_cycles_to_next_event;
    sid_irq_restore(save);
}
