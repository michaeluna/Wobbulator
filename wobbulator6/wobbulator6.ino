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

uint16_t smoothPhotocell(uint16_t reading) {
  constexpr uint8_t window = 4;
  static uint16_t samples[window];
  static uint16_t total;
  static uint8_t index;
  static bool initialized;
  if (!initialized) {
    for (uint8_t i = 0; i < window; ++i) {
      samples[i] = reading;
    }
    total = reading * window;
    initialized = true;
  }

  total -= samples[index];
  samples[index] = reading;
  total += reading;
  index = (index + 1) % window;
  return (total + window / 2) / window;
}

uint8_t cMajorDegree(uint16_t reading) {
  return (reading * 36u) >> 10;
}

uint8_t cMajorNote(uint16_t reading) {
  static const uint8_t degrees[] = {0, 2, 4, 5, 7, 9, 11};
  constexpr int16_t deadband = 4;
  static uint8_t heldDegree = 36; // Uninitialized; valid degrees are 0-35.
  uint8_t degree = cMajorDegree(reading);
  if (heldDegree == 36) {
    heldDegree = degree;
  } else if (degree > heldDegree) {
    heldDegree = cMajorDegree(max(0, (int16_t)reading - deadband));
  } else if (degree < heldDegree) {
    heldDegree = cMajorDegree(min(1023, (int16_t)reading + deadband));
  }
  return 36 + 12 * (heldDegree / 7) + degrees[heldDegree % 7];
}

void pollControls() {
  // One analog input per control tick; each input is refreshed at 64 Hz.
  static uint8_t slot;
  switch (slot) {
    case 0: {
      uint16_t light = smoothPhotocell(mozziAnalogRead(A4));
      uint8_t tunedNote = cMajorNote(light);
      baseHz = digitalRead(2) == HIGH ? mtof(tunedNote) : light;
      waveform = digitalRead(3) == HIGH ? SIN2048_DATA : TRIANGLE_VALVE_2048_DATA;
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
      // Allow a few ADC counts at the bottom for a reliable off position.
      if (reading <= 3) {
        pitchStep = 0;
        pitchPhase = 0;
      } else {
        uint16_t position = (uint32_t)(reading - 4) * 1023 / 1019;
        pitchStep = (uint32_t)potRate(position, (oneHz + 5) / 10, 25 * oneHz) << 14;
        pitchDepth = 256 + (uint32_t)position * (11 * 256) / 1023;
      }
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

uint16_t pitchRatio() {
  if (pitchStep == 0) {
    return 32768; // Unity in Q15.
  }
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
  return ratio;
}

void updatePitch() {
  uint32_t target = ((uint32_t)baseHz * pitchRatio()) << 3;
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

void updateLeds() {
  constexpr uint8_t upperHalf = 0x80;
  uint8_t leds = 0;
  if (tremEnabled && ((tremPhase >> 24) & upperHalf)) {
    leds |= _BV(PD4);
  }
  if (phaseEnabled && ((driftPhase >> 24) & upperHalf)) {
    leds |= _BV(PD5);
  }
  // D6 is reserved for the former delay control (A1).
  if (pitchStep && ((pitchPhase >> 24) & upperHalf)) {
    leds |= _BV(PD7);
  }
  PORTD = (PORTD & 0x0F) | leds; // Preserve D0-D3, including the switch pull-ups.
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
  updateLeds();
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
