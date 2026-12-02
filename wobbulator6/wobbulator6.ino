/*  Wobbulator 6
 *
 *  Mozzi-based light-controlled synthesizer. This is a corrected copy of
 *  wobbulator5.ino; the original sketch remains unchanged.
 */

#include <MozziGuts.h>
#include <Phasor.h>
#include <Oscil.h>
#include <tables/triangle_valve_2048_int8.h>
#include <tables/sin2048_int8.h>
#include <Line.h>
#include <mozzi_midi.h>

#define CONTROL_RATE 512

static_assert(TRIANGLE_VALVE_2048_NUM_CELLS == 2048 && SIN2048_NUM_CELLS == 2048,
              "Waveform lookup requires 2048-sample tables");
Oscil<TRIANGLE_VALVE_2048_NUM_CELLS, AUDIO_RATE> waveform(TRIANGLE_VALVE_2048_DATA);

Oscil<SIN2048_NUM_CELLS, CONTROL_RATE> kTremelo(SIN2048_DATA);
Line<unsigned int> aGain;

Phasor<AUDIO_RATE> carrierPhase;
Phasor<AUDIO_RATE> driftPhase;

int freq = 0;
bool phasorDetuned = false;
int lfoChooser = 0;
uint8_t lfoPhase = 0;
int tremRate = 0;
int note = 0;
int gliss = 0;
int ledcounter = 0;
int timer = 0;
int fnote = 0;

void setup() {
  kTremelo.setFreq(5.5f);

  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, OUTPUT);
  pinMode(5, OUTPUT);
  pinMode(6, OUTPUT);
  pinMode(7, OUTPUT);

  startMozzi(CONTROL_RATE);
}

void updateControl() {
  tremRate = mozziAnalogRead(A3) / 32;
  if (tremRate > 0) {
    kTremelo.setFreq(tremRate);
    unsigned int controlGain = (128u + kTremelo.next()) << 8;
    aGain.set(controlGain, AUDIO_RATE / CONTROL_RATE);
  }

  lfoChooser = mozziAnalogRead(A2);
  note = mozziAnalogRead(A4);
  fnote = note;
  note = map(note, 0, 1023, 33, 105); // A1 to A7

  // Light exactly one LED according to photocell value.
  timer++;
  if (timer >= 10) {
    ledcounter = constrain(map(mozziAnalogRead(A4), 300, 800, 4, 7), 4, 7);
    for (int pin = 4; pin <= 7; pin++) {
      digitalWrite(pin, pin == ledcounter ? HIGH : LOW);
    }
  }
  if (timer > 11) {
    timer = 0;
  }

  gliss = digitalRead(2);
  // D3 open selects sine; D3 grounded selects triangle.
  waveform.setTable(digitalRead(3) == HIGH ? SIN2048_DATA : TRIANGLE_VALVE_2048_DATA);

  // A2 controls LFO depth. A fixed triangle phase advances at 2 Hz:
  // 512 control updates / 256 phase steps = two cycles per second.
  int lfoDepth = map(lfoChooser, 0, 1023, 0, 12);
  int triangle = (lfoPhase < 128) ? lfoPhase : 255 - lfoPhase;
  int lfoOffset = (triangle * lfoDepth) / 127;
  lfoPhase++;

  if (gliss == HIGH) {
    // Quantized mode: modulate in semitones, constrain before Mozzi's
    // 128-entry lookup, then convert the MIDI note to hertz.
    int modulatedNote = constrain(note - lfoOffset, 1, 127);
    freq = mtof(modulatedNote);
  } else {
    // Continuous mode retains the raw photocell-to-hertz behavior. Scale
    // the same LFO shape to a modest maximum deviation of 96 Hz.
    int lfoHzDepth = map(lfoChooser, 0, 1023, 0, 96);
    int lfoHzOffset = (triangle * lfoHzDepth) / 127;
    freq = fnote - lfoHzOffset;
  }

  // Prevent modulation from requesting a negative oscillator frequency.
  freq = max(freq, 0);
  int detuneReading = mozziAnalogRead(A0);
  // The lower half of the pot covers 0-1 Hz, the upper half 1-10 Hz.
  float detuneHz = detuneReading <= 512
      ? detuneReading / 512.0f
      : 1.0f + (detuneReading - 512) * (9.0f / 511.0f);
  phasorDetuned = detuneReading != 0;
  carrierPhase.setFreq(freq);
  driftPhase.setFreq(detuneHz);
}

int updateAudio() {
  uint32_t phase = carrierPhase.next();
  int sample = waveform.atIndex(phase >> 21); // Top 11 bits index the 2048-sample table.

  if (phasorDetuned) {
    uint32_t wetPhase = phase + driftPhase.next();
    int wet = waveform.atIndex(wetPhase >> 21);
    // Keep the photocell-pitched voice dominant and leave room for both voices.
    sample = (3 * sample + wet) / 4;
  }

  if (tremRate == 0) {
    return sample;
  }
  return ((long)sample * aGain.next()) >> 16;
}

void loop() {
  audioHook();
}
