#ifndef PICO_SID_SYNTH_SID_ENGINE_H_
#define PICO_SID_SYNTH_SID_ENGINE_H_

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

void sid_engine_init(uint32_t sample_rate_hz);
void sid_engine_note_on(uint8_t midi_note, uint8_t velocity);
void sid_engine_note_off(uint8_t midi_note);
void sid_engine_trigger_voice(uint8_t voice, uint8_t midi_note, uint8_t velocity);
void sid_engine_release_voice(uint8_t voice);
void sid_engine_silence_voice(uint8_t voice);
void sid_engine_set_voice_frequency_hz(uint8_t voice, float frequency_hz);
void sid_engine_render_frame(int16_t *left, int16_t *right);
void sid_engine_queue_event(uint8_t chip, uint8_t addr, uint8_t value, uint32_t delta_cycles);
void sid_engine_set_channel_models(bool left_6581, bool right_6581);
void sid_engine_set_model(bool use_6581);
bool sid_engine_is_6581(void);
void sid_engine_set_split_channels(bool split);
bool sid_engine_get_split_channels(void);
void sid_engine_set_master_volume(float level);
float sid_engine_get_master_volume(void);
void sid_engine_set_soft_clip(bool enabled);
bool sid_engine_get_soft_clip(void);
void sid_engine_set_soft_clip_knee(float knee);
float sid_engine_get_soft_clip_knee(void);
void sid_engine_set_highpass_coeff(float coeff);
float sid_engine_get_highpass_coeff(void);
void sid_engine_set_stereo_blend(float blend);
float sid_engine_get_stereo_blend(void);
void sid_engine_set_waveform(uint8_t control_bits);
uint8_t sid_engine_get_waveform(void);
void sid_engine_set_pulse_width(uint16_t pulse_width);
uint16_t sid_engine_get_pulse_width(void);
void sid_engine_set_adsr(uint8_t attack, uint8_t decay, uint8_t sustain, uint8_t release);
void sid_engine_get_adsr(uint8_t *attack, uint8_t *decay, uint8_t *sustain, uint8_t *release);
void sid_engine_set_filter(uint16_t cutoff, uint8_t resonance, uint8_t mode_bits);
void sid_engine_get_filter(uint16_t *cutoff, uint8_t *resonance, uint8_t *mode_bits);
void sid_engine_all_notes_off(void);
typedef struct {
    uint8_t chip_mask;
    uint8_t addr;
    uint8_t value;
    uint32_t delta;
} sid_engine_queue_entry_t;

typedef struct {
    uint32_t depth;
    uint32_t capacity;
    uint32_t dropped;
    uint32_t cycles_to_next;
} sid_engine_queue_stats_t;
typedef struct {
    uint16_t voice_freq[3];
    uint8_t voice_control[3];
    uint8_t voice_envelope[3];
    uint16_t filter_cutoff;
    uint8_t filter_resonance;
    uint8_t filter_mode;
} sid_engine_monitor_t;

void sid_engine_get_monitor(sid_engine_monitor_t *out);
uint32_t sid_engine_get_queue_depth(void);
uint32_t sid_engine_get_dropped_event_count(void);
void sid_engine_reset_queue_state(void);
size_t sid_engine_peek_queue(sid_engine_queue_entry_t *out, size_t max_entries, uint32_t *cycles_to_next);
void sid_engine_get_queue_stats(sid_engine_queue_stats_t *stats);

#ifdef __cplusplus
}
#endif

#endif  // PICO_SID_SYNTH_SID_ENGINE_H_
