# Teeth

Teeth is a synthesizer firmware for the M-VAVE FM-1, built for aggressive, distorted and complex sounds. It has two engines, used one at a time:

- **Subtractive**: two oscillators (saw, pulse with PWM, triangle, sine) and noise. Unison on OSC 1, sync, FM, AM or RM from OSC 2 to OSC 1, and cross modulation.
- **Granular**: grains of a sample, tuned across the keyboard, for pads, drones and glitches.

Around the engines: two filter slots (multimode, scream, acid 303, comb) in series or parallel; a distortion in three possible positions (soft, hard, tube, fold, fuzz, rect, crush, cheb); two effect slots (chorus, delay, reverb, disperser, OTT) with a 3-band EQ and a clipper, in any order. Modulation comes from two envelopes with loop, two LFOs whose shapes are drawn with points, AGE (a chaos oscillator), four macros and a modulation matrix. Sounds are saved by name. MIDI covers program change, a preset CC and CC learn for any control.

## Try it

**[Open the emulator](https://kopunchproductions-boop.github.io/Teeth_FM1/emulator/teeth-emulator.html)** in Chrome or Edge, then click once to start the sound (or download `emulator/teeth-emulator.html` and open it offline). It is the firmware itself, built for the browser on the simulated FM-1. Use the screen and the knobs, your computer keyboard or a MIDI controller.

## Where things are

```
firmware/app/fmx/    the synth: engine (proto.c), real-time voices, pages, presets, saving, MIDI
firmware/app/gui/    the panel graphics (knobs, lit buttons, switches, rust)
web/fmx/             the browser emulator: build, page, a small C library, tests
tools/fmx/           generators for the settings list and the graphics
```

The details, in Italian, are in `web/fmx/README.md`.

## Status

The synth runs in the emulator. The FM-1 build is the next step: the engine still works in float and needs optimising, starting with the oversampling, before it fits the FM-1's 360 MHz.

## Based on Ravel

Teeth is a fork of [Ravel](https://github.com/De-Pattern/Ravel_FM1) by De-Pattern. It uses Ravel's platform layer for the FM-1 and its simulator. Ravel's own README is in `RAVEL_README.md`.

## License

GPL-3.0, as Ravel (see `LICENSE`).
