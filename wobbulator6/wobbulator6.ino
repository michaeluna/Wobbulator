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
constexpr uint16_t unityGain = 32768;
constexpr uint16_t phaseMixMax = 16384;
static_assert(AUDIO_RATE == phaseMixMax, "Phase mix ramps over one second at 16384 Hz");
Line<long> aGain;
uint16_t tremGain = unityGain;
uint16_t tremStartGain = unityGain;
uint16_t tremFadeTicks = CONTROL_RATE;
bool tremEnabled = false;
float tremHz = 0.0f;
float driftHz = 0.0f;
uint16_t phaseMix = 0;

Phasor<AUDIO_RATE> carrierPhase;
Phasor<AUDIO_RATE> driftPhase;

Phasor<CONTROL_RATE> pitchLfo;
bool phaseEnabled = false;
int note = 0;
int gliss = 0;
int ledcounter = 0;
int timer = 0;

void setup() {
  aGain.set((long)unityGain << 5);

  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  pinMode(4, OUTPUT);
  pinMode(5, OUTPUT);
  pinMode(6, OUTPUT);
  pinMode(7, OUTPUT);

  startMozzi(CONTROL_RATE);
}

float potRate(int reading, float minimumHz) {
  if (reading <= 512) {
    return minimumHz + reading * ((1.0f - minimumHz) / 512.0f);
  }
  return 1.0f + (reading - 512) * (9.0f / 511.0f);
}

void updateTremolo(int reading) {
  bool enabled = reading != 0;
  if (enabled != tremEnabled) {
    tremEnabled = enabled;
    tremStartGain = tremGain;
    tremFadeTicks = 0;
  }

  tremHz += (potRate(reading, 0.0f) - tremHz) * (1.0f / 128.0f);
  uint16_t targetGain = unityGain;
  if (enabled) {
    kTremelo.setFreq(tremHz);
    targetGain = (uint16_t)(128 + kTremelo.next()) << 7;
  }
  if (tremFadeTicks < CONTROL_RATE) {
    ++tremFadeTicks;
    targetGain = tremStartGain +
        ((long)targetGain - tremStartGain) * tremFadeTicks / CONTROL_RATE;
  }

  aGain.set((long)tremGain << 5, (long)targetGain << 5, AUDIO_RATE / CONTROL_RATE);
  tremGain = targetGain;
}

float pitchBendRatio(float semitones) {
  static const float ratios[] = {
    1.0000000f, 0.9438743f, 0.8908987f, 0.8408964f, 0.7937005f, 0.7491535f, 0.7071068f, 0.6674199f, 0.6299605f, 0.5946036f, 0.5612310f, 0.5297315f, 0.5000000f
  };
  uint8_t whole = (uint8_t)semitones;
  if (whole >= 12) {
    return ratios[12];
  }
  return ratios[whole] + (ratios[whole + 1] - ratios[whole]) * (semitones - whole);
}

void updateControl() {
  updateTremolo(mozziAnalogRead(A3));
  int pitchReading = mozziAnalogRead(A2);
  int photocell = mozziAnalogRead(A4);
  note = map(photocell, 0, 1023, 33, 105); // A1 to A7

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

  // A2 increases the speed and maximum downward bend together.
  pitchLfo.setFreq(potRate(pitchReading, 0.1f));
  uint16_t lfoPosition = pitchLfo.next() >> 16;
  uint16_t triangle = lfoPosition < 32768 ? lfoPosition : 65535 - lfoPosition;
  float depth = 1.0f + pitchReading * (11.0f / 1023.0f);
  float baseHz = gliss == HIGH ? mtof(note) : photocell;
  carrierPhase.setFreq(baseHz * pitchBendRatio(depth * (triangle / 32767.0f)));

  int detuneReading = mozziAnalogRead(A0);
  phaseEnabled = detuneReading != 0;
  driftHz += (potRate(detuneReading, 0.0f) - driftHz) * (1.0f / 128.0f);
  driftPhase.setFreq(driftHz);
}

int updateAudio() {
  uint32_t phase = carrierPhase.next();
  int sample = waveform.atIndex(phase >> 21);

  if (phaseEnabled) {
    if (phaseMix < phaseMixMax) {
      ++phaseMix;
    }
  } else if (phaseMix > 0) {
    --phaseMix;
  }
  if (phaseMix > 0) {
    uint32_t wetPhase = phase + driftPhase.next();
    int wet = waveform.atIndex(wetPhase >> 21);
    int thirdHarmonic = waveform.atIndex((wetPhase * 3u) >> 21);
    wet = (wet + thirdHarmonic) / 2;
    // The wet voice fades up to 25% over one second.
    sample += ((long)(wet - sample) * phaseMix) / 65536L;
  }

  long gain = aGain.next() >> 5;
  return ((long)sample * gain) >> 15;
}

void loop() {
  audioHook();
}
