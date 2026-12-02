/* Wobbulator 6, a Mozzi-based light-controlled synthesizer. */

#include <MozziGuts.h>
#include <tables/triangle_valve_2048_int8.h>
#include <tables/sin2048_int8.h>
#include <mozzi_midi.h>

#define CONTROL_RATE 256

static_assert(AUDIO_RATE == 16384 && TRIANGLE_VALVE_2048_NUM_CELLS == 2048 &&
              SIN2048_NUM_CELLS == 2048, "Fixed-point scales require 16 kHz audio and 2048-entry tables");

constexpr uint16_t oneHz = 1024; // Pot rates in Q10 Hz.
constexpr int16_t unityGain = 256; // Audio gain in Q8.
constexpr uint16_t samplesPerTick = AUDIO_RATE / CONTROL_RATE;
const int8_t* waveform = TRIANGLE_VALVE_2048_DATA;

uint32_t carrierPhase, driftPhase, tremPhase, pitchPhase;
int32_t carrierSlew;
uint32_t carrierStep, driftStep, driftTarget, tremStep, tremTarget, pitchStep;
uint16_t pitchDepth = 256; // Semitones in Q8.
uint16_t baseHz;
uint16_t phaseFade;
uint8_t phaseMix; // Wet mix in Q8, capped at 64 (25 percent).
bool phaseEnabled;
bool tremEnabled;
uint16_t tremFade = CONTROL_RATE;
int16_t tremStartGain = unityGain;
int16_t tremGain = unityGain;
int16_t audioGain = unityGain * samplesPerTick;
int16_t audioGainStep;

int8_t waveSample(const int8_t* table, uint32_t phase) {
  return (int8_t)pgm_read_byte(table + (phase >> 21));
}

// All three rate controls reach 1 Hz at the midpoint.
uint16_t potRate(uint16_t reading, uint16_t minimum, uint16_t maximum) {
  if (reading <= 512) {
    return minimum + ((uint32_t)reading * (oneHz - minimum) >> 9);
  }
  return oneHz + (uint32_t)(reading - 512) * (maximum - oneHz) / 511;
}

uint32_t easeStep(uint32_t step, uint32_t target) {
  int32_t delta = (int32_t)target - (int32_t)step;
  if (delta > -32 && delta < 32) {
    return target;
  }
  return step + delta / 32;
}

void pollControls() {
  // One analog input per control tick; each input is refreshed at 64 Hz.
  static uint8_t slot;
  switch (slot) {
    case 0: {
      uint16_t light = mozziAnalogRead(A4);
      baseHz = digitalRead(2) == HIGH ? mtof((int)map(light, 0, 1023, 33, 105)) : light;
      waveform = digitalRead(3) == HIGH ? SIN2048_DATA : TRIANGLE_VALVE_2048_DATA;

      static uint8_t litPin;
      uint8_t pin = constrain(map(light, 300, 800, 4, 7), 4, 7);
      if (pin != litPin) {
        if (litPin) {
          digitalWrite(litPin, LOW);
        }
        digitalWrite(pin, HIGH);
        litPin = pin;
      }
      break;
    }
    case 1: {
      uint16_t reading = mozziAnalogRead(A0);
      phaseEnabled = reading != 0;
      driftTarget = (uint32_t)potRate(reading, 0, 10 * oneHz) << 8;
      break;
    }
    case 2: {
      uint16_t reading = mozziAnalogRead(A2);
      pitchStep = (uint32_t)potRate(reading, (oneHz + 5) / 10, 25 * oneHz) << 14;
      pitchDepth = 256 + (uint32_t)reading * (11 * 256) / 1023;
      break;
    }
    case 3: {
      uint16_t reading = mozziAnalogRead(A3);
      bool enabled = reading != 0;
      if (enabled != tremEnabled) {
        tremEnabled = enabled;
        tremStartGain = tremGain;
        tremFade = 0;
      }
      tremTarget = (uint32_t)potRate(reading, 0, 25 * oneHz) << 14;
      break;
    }
  }
  slot = (slot + 1) & 3;
}

void updatePitch() {
  static const uint16_t ratios[] PROGMEM = {
    32768, 30929, 29193, 27554, 26008, 24548, 23170, 21870, 20643, 19484, 18390, 17358, 16384
  };
  pitchPhase += pitchStep;
  uint16_t position = pitchPhase >> 16;
  uint16_t triangle = position < 32768 ? position : 65536UL - position;
  uint16_t bend = (uint32_t)pitchDepth * triangle >> 15;
  uint8_t whole = bend >> 8;
  uint8_t fraction = bend;
  uint16_t ratio = pgm_read_word(ratios + whole);
  if (fraction) {
    uint16_t nextRatio = pgm_read_word(ratios + whole + 1);
    ratio -= (uint32_t)(ratio - nextRatio) * fraction >> 8;
  }
  uint32_t target = ((uint32_t)baseHz * ratio) << 3;
  carrierSlew = ((int32_t)target - (int32_t)carrierStep) / (int16_t)samplesPerTick;
}

void updateTremolo() {
  if (!tremEnabled && tremFade == CONTROL_RATE) {
    audioGain = unityGain * samplesPerTick;
    audioGainStep = 0;
    return;
  }

  int16_t target = unityGain;
  if (tremEnabled) {
    tremStep = easeStep(tremStep, tremTarget);
    tremPhase += tremStep;
    target = 128 + waveSample(SIN2048_DATA, tremPhase);
  }
  if (tremFade < CONTROL_RATE) {
    ++tremFade;
    target = tremStartGain + ((int32_t)(target - tremStartGain) * tremFade >> 8);
  }

  // Keep six fractional gain bits so each 64-sample ramp reaches its target.
  audioGain = tremGain * samplesPerTick;
  audioGainStep = target - tremGain;
  tremGain = target;
}

void setup() {
  pinMode(2, INPUT_PULLUP);
  pinMode(3, INPUT_PULLUP);
  for (uint8_t pin = 4; pin <= 7; ++pin) {
    pinMode(pin, OUTPUT);
  }
  startMozzi(CONTROL_RATE);
}

void updateControl() {
  pollControls();
  updatePitch();
  updateTremolo();

  if (phaseEnabled && phaseFade < CONTROL_RATE) {
    ++phaseFade;
  } else if (!phaseEnabled && phaseFade) {
    --phaseFade;
  }
  phaseMix = phaseFade >> 2;
  driftStep = easeStep(driftStep, driftTarget);
}

int updateAudio() {
  carrierStep += carrierSlew;
  carrierPhase += carrierStep;
  int16_t sample = waveSample(waveform, carrierPhase);
  if (phaseMix) {
    driftPhase += driftStep;
    uint32_t wetPhase = carrierPhase + driftPhase;
    int16_t wet = (waveSample(waveform, wetPhase) + waveSample(waveform, wetPhase * 3u)) >> 1;
    sample += ((wet - sample) * (int16_t)phaseMix + 128) >> 8;
  }

  audioGain += audioGainStep;
  return (sample * (audioGain >> 6)) >> 8;
}

void loop() {
  audioHook();
}
