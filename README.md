# Wobbulator - Phase Distortion

A phase-distortion variant of [Wobbulator](https://github.com/michaeluna/Wobbulator) for an ATmega328P Arduino Nano with Mozzi and mono PWM audio on D9.

D3 open selects the hollow sine-based voice. D3 grounded selects the zappy resonant voice. A0 sweeps the phase-distortion resonance from off through 60 Hz, with 1 Hz at the midpoint. The hollow voice fades from 20% resonant mix with the sweep off to 50% when engaged. The zappy voice fades from 50% with the sweep off to 90% when engaged. Hollow sweeps the resonant oscillator from 1x to 2x the note frequency, and zappy sweeps from 1.5x to 4x. The resonance stays at full strength at high pitches for this aliasing test.

D2 open selects C-major notes from C2 to C8. D2 grounded selects continuous pitch from about 16.4 Hz to 1023 Hz. A2 controls centered pitch modulation up to 60 Hz. Maximum pitch depth is half a semitone in each direction in Hollow and one octave in each direction in Zappy. A3 controls tremolo up to 60 Hz. A4 is the photocell. D4, D5 and D7 follow the tremolo, resonance sweep and pitch modulation respectively. A1 adds a quiet sine voice driven by a 64 Hz history of base pitches in either pitch mode. It trails note changes and slides independently of the pitch LFO. Fully down bypasses it. Turn it up for roughly 31 ms to 1 second of pitch delay. D6 is reserved.
