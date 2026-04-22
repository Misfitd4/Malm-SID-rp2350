# Malm Aurora RP2350

`Malm Aurora` is a clean break from the old `reSID` path.

This sibling project is the RP2350-targeted port of the current Teensy synth.

It keeps the current Malm beta control-surface behavior and panel mapping, but retargets the board wiring to the new RP2350 PCB.

This project is intentionally **not** a SID emulator. It keeps the current Malm beta hardware, USB/DIN MIDI, and I2S DAC wiring, but replaces chip emulation with a native virtual-analog engine:

- 6-voice polyphony
- dual oscillators plus sub per voice
- continuous waveform morph instead of fixed SID wave bits
- stable glide/envelope handling
- multimode state-variable filter
- no SID register model and no VICE serial SID player path

## Files

- `Malm-Aurora-rp2350.ino`
  Main RP2350 sketch copy, MIDI handling, control mapping, and audio graph.
- `malm_engine.h` / `malm_engine.cpp`
  The new Malm synth engine.
- `control_surface.h` / `control_surface.cpp`
  Reused hardware scanner for the current Malm beta panel, now with RP2350 pin mapping.
- `malm_hardware.h`
  Local RP2350 hardware map so this project stays standalone.

## Audio Wiring

RP2350 PCB wiring for the PCM5102 board:

- `GPIO6` -> `DIN`
- `GPIO10` -> `LCK`
- `GPIO11` -> `BCK`
- `GPIO12` -> `SCK`

## RP2350 PCB Pin Map

- `GPIO0` -> MIDI DIN input
- `GPIO1` -> `MUX_S0`
- `GPIO2` -> `MUX_S1`
- `GPIO3` -> `MUX_S2`
- `GPIO4` -> `MUX_S3`
- `GPIO5` -> PCF8575 interrupt
- `GPIO8` -> I2C SDA
- `GPIO9` -> I2C SCL
- `GPIO26` -> `MUX0_SIG`
- `GPIO27` -> `MUX1_SIG`
- `GPIO28` -> `MUX2_SIG`

## Build

The RP2350 Arduino core is not installed on this machine yet, so this project is currently a source-level port target, not a verified build.

The major remaining porting work is:

- keep USB MIDI as the initial MIDI backend, with DIN MIDI deferred
- replace the Teensy-only audio backend (`Audio.h`, `AudioOutputI2S`, Teensy effects)
- retarget any Teensy-specific MIDI or serial assumptions
- choose the exact RP2350 Arduino core/toolchain and board target

## Current RP2350 Direction

- `control_surface.cpp` is being ported first
- USB MIDI is the first MIDI target
- the sketch is now structured around Arduino-Pico with Adafruit TinyUSB selected as the USB stack
- DIN MIDI is intentionally not part of the first RP2350 bring-up

## Current Control Mapping

- `Wave Preset` -> oscillator morph
- `Pulse Width` -> pulse width / hollow-wave character
- `Detune` -> oscillator spread
- `Cutoff` / `Resonance` / `Filter Type` -> filter
- `VCA ADSR` -> amp envelope
- `Volume` -> engine master level
- `Glide` -> portamento

This is the first clean engine split, not the final voice architecture. The point is to establish a stable Malm-native synth core we can evolve without dragging SID compatibility behind it.
