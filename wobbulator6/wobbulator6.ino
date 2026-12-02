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
#include <ControlDelay.h>
#include <RollingAverage.h>

#define CONTROL_RATE 512

// Delay taps must remain inside the 128-cell ControlDelay buffer.
unsigned int echo_cells_1 = 1;
unsigned int echo_cells_2 = 4;
unsigned int echo_cells_3 = 15;

ControlDelay<128, int> kDelay;

// Retained from the original sketch for future waveform expansion.
Oscil<TRIANGLE_VALVE_2048_NUM_CELLS, AUDIO_RATE> aSig(TRIANGLE_VALVE_2048_DATA);
Oscil<TRIANGLE_VALVE_2048_NUM_CELLS, AUDIO_RATE> aSigb(TRIANGLE_VALVE_2048_DATA);
Oscil<TRIANGLE_VALVE_2048_NUM_CELLS, AUDIO_RATE> aSigc(TRIANGLE_VALVE_2048_DATA);
Oscil<TRIANGLE_VALVE_2048_NUM_CELLS, AUDIO_RATE> aSigd(TRIANGLE_VALVE_2048_DATA);

Oscil<SIN2048_NUM_CELLS, CONTROL_RATE> kTremelo(SIN2048_DATA);
Line<unsigned int> aGain;

Oscil<SIN2048_NUM_CELLS, AUDIO_RATE> aSin0(SIN2048_DATA);
Oscil<SIN2048_NUM_CELLS, AUDIO_RATE> aSin1(SIN2048_DATA);
Oscil<SIN2048_NUM_CELLS, AUDIO_RATE> aSin2(SIN2048_DATA);
Oscil<SIN2048_NUM_CELLS, AUDIO_RATE> aSin3(SIN2048_DATA);

RollingAverage<int, 32> kAverage;

Phasor<AUDIO_RATE> aPhasor1;
Phasor<AUDIO_RATE> aPhasor2;

AudioDelay<256> aDel;

int freq = 0;
int freq2 = 0;
bool phasorDetuned = false;
int lfoChooser = 0;
uint8_t lfoPhase = 0;
int tremRate = 0;
int note = 0;
int gliss = 0;
int ledcounter = 0;
int timer = 0;
int waveselect = 0;
int dtime = 0;
int fnote = 0;

void setup() {
  aSig.setFreq(mtof(65.f));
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
  // Map the knob to a safe base delay. The largest read is base * 8,
  // so limiting the base to 15 keeps all reads within cells 0..127.
  dtime = mozziAnalogRead(A1);
  echo_cells_3 = map(dtime, 0, 1023, 1, 15);
  echo_cells_2 = echo_cells_3 * 4;
  echo_cells_1 = echo_cells_3;
  kDelay.set(echo_cells_1);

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
  waveselect = digitalRead(3);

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
  freq2 = freq;
  aSin0.setFreq(freq2);
  aSin1.setFreq(kDelay.next(freq2));
  aSin2.setFreq(kDelay.read(echo_cells_2));
  aSin3.setFreq(kDelay.read(echo_cells_3 * 8));

  int detuneReading = mozziAnalogRead(A0);
  // The lower half of the pot covers 0-1 Hz, the upper half 1-10 Hz.
  float detuneHz = detuneReading <= 512
      ? detuneReading / 512.0f
      : 1.0f + (detuneReading - 512) * (9.0f / 511.0f);
  phasorDetuned = detuneReading != 0;
  aPhasor1.setFreq(freq);
  aPhasor2.setFreq(freq + detuneHz);
}

int updateAudio() {
  char asig1 = (char)(aPhasor1.next() >> 24);
  char asig2 = (char)(aPhasor2.next() >> 24);

  if (waveselect == LOW) {
    int phased = phasorDetuned ? (asig1 - asig2) / 2 : asig1;
    if (tremRate == 0) {
      return phased;
    }
    return ((long)phased * aGain.next()) >> 16;
  }

  return 3 * ((int)aSin0.next() + aSin1.next() +
              (aSin2.next() >> 1) + (aSin3.next() >> 2)) >> 3;
}

void loop() {
  audioHook();
}
