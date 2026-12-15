# Wobbulator - Phase Distortion

A light-controlled synth for the ATmega328P Arduino Nano. It uses Mozzi and sends mono PWM audio on D9.

## Quick start

[Open the Wobbulator Control Diagram](docs/wobbulator-control-diagram.pdf) for a one-page faceplate map and control guide. Print it in portrait at **Actual Size (100%)** on a **4 × 6 inch** label.

The 9V battery is in the body compartment. Connect the rear-panel 1/4-inch audio output to an amplifier or effects pedal. Use the photocell to play pitch with light and shadow.

## Controls

| Faceplate | What it does |
| --- | --- |
| Voice (D3) | Open selects Hollow, a smoother sine-based voice. Grounded selects Zappy, with stronger resonance. |
| Tune / Gliss (D2) | Open selects C-major notes from C2 to C8. Grounded selects continuous pitch from about 16.4 Hz to 1023 Hz. |
| Pitch (A4) | The photocell controls the note or continuous pitch. |
| Phase (A0) | Sets the resonance sweep rate up to 60 Hz. Hollow sweeps through 1×–2× wavetables and fades from about 20% to 50% wet. Zappy sweeps through 2×–4× wavetables and fades from about 50% to 90% wet. |
| Echo (A1) | Sets the time of a single sine echo, from off at zero to one second. The echo follows saved pitch and tremolo and fades in to 40% wet. |
| Wobble (A2) | Increases the rate and depth of pitch modulation up to 60 Hz. Maximum depth is ±½ semitone in Hollow and ±1 octave in Zappy. |
| Tremolo (A3) | Pulses the volume at up to 30 Hz. Turning it off fades back to full volume over one second. |
| Vol / On-Off | Sets output level and switches power. |

The effect LEDs stay lit when their controls are off. D4, D5, and D7 blink with tremolo, resonance, and pitch modulation. D6 blinks at the echo period with a 50% duty cycle, limited by the LED update rate at very short settings.
