/* Wobbulator 6 - Phase Distortion, a Mozzi-based light-controlled synthesizer. */

#include <MozziGuts.h>
#include <tables/sin2048_int8.h>
#include <mozzi_midi.h>

#define CONTROL_RATE 256

static_assert(AUDIO_RATE == 16384 &&
              SIN2048_NUM_CELLS == 2048, "Fixed-point scales require 16 kHz audio and 2048-entry tables");

constexpr uint16_t oneHz = 1024; // Pot rates in Q10 Hz.
constexpr int16_t unityGain = 256; // Audio gain in Q8.
constexpr uint16_t samplesPerTick = AUDIO_RATE / CONTROL_RATE;
constexpr uint16_t maximumLfoRateQ10 = 60 * oneHz;
constexpr uint8_t echoControlDivider = 4;
constexpr uint8_t echoBufferSize = 64;
constexpr uint8_t minimumEchoDelay = 2;
constexpr uint8_t maximumEchoMix = 48; // 18.75 percent in Q8.
constexpr uint8_t lowestNote = 36; // C2
constexpr uint8_t highestNote = 108; // C8
constexpr uint8_t scaleSize = (highestNote - lowestNote) / 12 * 7 + 1;
constexpr uint32_t lowestGlissPitchQ4 = 262; // C0, approximately 16.35 Hz.
constexpr uint32_t highestGlissPitchQ4 = 1023UL << 4;

uint32_t carrierPhase, resonancePhase, phaseLfoPhase, tremPhase, pitchPhase;
int32_t carrierSlew, resonanceSlew;
uint32_t carrierStep, resonanceStep, phaseLfoStep, phaseLfoTarget;
uint32_t tremStep, tremTarget, pitchStep;
uint16_t pitchAmountQ8;
uint32_t basePitchQ4;
uint32_t glideStartQ4;
uint32_t glideTargetQ4;
constexpr uint8_t tunedGlideTicks = 12; // Match the reference's three ticks at 64 Hz.
uint8_t glideTick = tunedGlideTicks;
bool tunedPitchMode;
uint16_t phaseFade;
uint8_t phaseMix; // PD voice proportion in Q8.
bool zappyVoice;
uint16_t voiceBlend; // 0 for hollow, 256 for zappy.
bool phaseEnabled;
bool tremEnabled;
uint16_t tremFade = CONTROL_RATE;
int16_t tremStartGain = unityGain;
int16_t tremGain = unityGain;
int16_t audioGain = unityGain * samplesPerTick;
int16_t audioGainStep;
uint16_t echoHistory[echoBufferSize]; // Base pitch in eighths of a hertz.
uint8_t echoWrite;
uint8_t echoCount;
uint8_t echoDelay = minimumEchoDelay;
uint8_t echoDelayTarget = minimumEchoDelay;
uint8_t echoMix;
int16_t echoGain;
int8_t echoGainStep;
bool echoEnabled;
uint32_t echoPhase, echoStep;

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
  constexpr uint8_t smoothingWeightQ8 = 37; // About 100 ms at 64 readings/second.
  static int32_t smoothedQ8;
  static bool initialized;
  int32_t targetQ8 = (int32_t)reading << 8;
  if (!initialized) {
    smoothedQ8 = targetQ8;
    initialized = true;
  } else {
    smoothedQ8 += ((targetQ8 - smoothedQ8) * smoothingWeightQ8) >> 8;
  }
  return (smoothedQ8 + 128) >> 8;
}

uint8_t cMajorNote(uint16_t reading) {
  static const uint8_t degrees[] PROGMEM = {0, 2, 4, 5, 7, 9, 11};
  uint8_t degree = (reading * scaleSize) >> 10;
  return lowestNote + 12 * (degree / 7) + pgm_read_byte(degrees + degree % 7);
}

uint8_t stabilizeMidiNote(uint8_t note) {
  constexpr uint8_t stabilitySamples = 2;
  static uint8_t stableNote = lowestNote;
  static uint8_t candidate = lowestNote;
  static uint8_t samples;
  if (note != candidate) {
    candidate = note;
    samples = 1;
  } else if (samples < stabilitySamples) {
    ++samples;
  }
  if (samples >= stabilitySamples) {
    stableNote = candidate;
  }
  return stableNote;
}

void updatePhotocellPitch(uint16_t reading, bool tuned) {
  static uint8_t lastTunedNote;
  uint16_t light = smoothPhotocell(reading);
  uint8_t note = stabilizeMidiNote(cMajorNote(light));
  if (!tuned) {
    basePitchQ4 = lowestGlissPitchQ4 +
        ((uint32_t)light * (highestGlissPitchQ4 - lowestGlissPitchQ4) + 511) / 1023;
    glideTick = tunedGlideTicks;
  } else if (!tunedPitchMode || note != lastTunedNote) {
    glideStartQ4 = basePitchQ4;
    glideTargetQ4 = (uint32_t)Q16n16_mtof((Q16n16)note << 16) >> 12;
    glideTick = 0;
  }
  tunedPitchMode = tuned;
  lastTunedNote = note;
}

void pollControls() {
  // Read one analog input per tick. A1 and A3 share one slot at 32 Hz each.
  static uint8_t slot;
  switch (slot) {
    case 0: {
      updatePhotocellPitch(mozziAnalogRead<10>(A4), digitalRead(2) == HIGH);
      zappyVoice = digitalRead(3) == LOW;
      break;
    }
    case 1: {
      uint16_t reading = mozziAnalogRead(A0);
      phaseEnabled = reading != 0;
      phaseLfoTarget = (uint32_t)potRate(reading, 0, maximumLfoRateQ10) << 14;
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
        pitchStep = (uint32_t)potRate(position, (oneHz + 5) / 10, maximumLfoRateQ10) << 14;
        pitchAmountQ8 = ((uint32_t)position * 256 + 511) / 1023;
      }
      break;
    }
    case 3: {
      static bool pollEcho;
      pollEcho = !pollEcho;
      if (pollEcho) {
        static uint16_t lastEchoReading;
        uint16_t reading = mozziAnalogRead<10>(A1);
        echoEnabled = echoEnabled ? reading > 3 : reading >= 7;
        if (echoEnabled && (reading == 1023 || abs((int)reading - (int)lastEchoReading) >= 4)) {
          lastEchoReading = reading;
          echoDelayTarget = minimumEchoDelay +
              (uint32_t)(reading - 4) * (echoBufferSize - 1 - minimumEchoDelay) / 1019UL;
        }
        break;
      }
      uint16_t reading = mozziAnalogRead(A3);
      bool enabled = reading != 0;
      if (enabled != tremEnabled) {
        tremEnabled = enabled;
        tremStartGain = tremGain;
        tremFade = 0;
      }
      tremTarget = (uint32_t)potRate(reading, 0, maximumLfoRateQ10) << 14;
      break;
    }
  }
  slot = (slot + 1) & 3;
}

uint16_t pitchRatio() {
  if (pitchStep == 0) {
    return 16384; // Unity in Q14.
  }
  static const uint16_t ratios[] PROGMEM = {
    8192, 8679, 9195, 9742, 10321, 10935, 11585, 12274, 13004, 13777, 14596, 15464, 16384, 17358, 18390, 19484, 20643, 21870, 23170, 24548, 26008, 27554, 29193, 30929, 32768
  };
  pitchPhase += pitchStep;
  uint16_t position = pitchPhase >> 16;
  uint16_t triangle = position < 32768 ? position : 65536UL - position;
  int32_t bipolar = (int32_t)triangle * 2 - 32768;

  // Fade the maximum depth with the voice switch, from half to twelve semitones.
  uint16_t maximumDepthQ8 = 128 + ((2944UL * voiceBlend) >> 8);
  uint16_t depthQ8 = (uint32_t)maximumDepthQ8 * pitchAmountQ8 >> 8;
  uint16_t offset = 3072 + bipolar * depthQ8 / 32768;
  uint8_t whole = offset >> 8;
  uint8_t fraction = offset;
  uint16_t ratio = pgm_read_word(ratios + whole);
  if (fraction) {
    uint16_t nextRatio = pgm_read_word(ratios + whole + 1);
    ratio += (uint32_t)(nextRatio - ratio) * fraction >> 8;
  }
  return ratio;
}

int32_t phaseSlew(uint32_t target, uint32_t current) {
  // Divide the unsigned distance before converting it to a signed increment.
  if (target >= current) {
    return (int32_t)((target - current) / samplesPerTick);
  }
  return -(int32_t)((current - target) / samplesPerTick);
}

uint32_t updatePitch() {
  if (glideTick < tunedGlideTicks) {
    ++glideTick;
    int32_t distance = (int32_t)glideTargetQ4 - (int32_t)glideStartQ4;
    basePitchQ4 = glideStartQ4 + distance * glideTick / tunedGlideTicks;
  }
  uint32_t target = basePitchQ4 * pitchRatio();
  carrierSlew = phaseSlew(target, carrierStep);
  return target;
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
  if (phaseEnabled && ((phaseLfoPhase >> 24) & upperHalf)) {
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

void updatePhaseDistortion(uint32_t pitchStepTarget) {
  if (phaseEnabled && phaseFade < CONTROL_RATE) {
    ++phaseFade;
  } else if (!phaseEnabled && phaseFade) {
    --phaseFade;
  }
  phaseLfoStep = easeStep(phaseLfoStep, phaseLfoTarget);
  phaseLfoPhase += phaseLfoStep;
  uint16_t position = phaseLfoPhase >> 16;
  uint16_t triangle = position < 32768 ? position : 65536UL - position;
  uint16_t sweep = (uint32_t)triangle * phaseFade >> 15;

  if (zappyVoice && voiceBlend < 256) {
    voiceBlend += 16;
  } else if (!zappyVoice && voiceBlend) {
    voiceBlend -= 16;
  }

  uint16_t hollowMix = 51 + ((77u * phaseFade) >> 8); // Fade from 20% to 50%.
  uint16_t zappyMix = 128 + ((102u * phaseFade) >> 8); // Fade from 50% to 90%.
  phaseMix = hollowMix + ((zappyMix - hollowMix) * voiceBlend >> 8);

  // Match the optotheremin's resonant counter, synced to the base oscillator.
  // A0 sweeps the counter's frequency ratio instead of detuning a second note.
  uint16_t hollowExcess = sweep; // 1x to 2x.
  uint16_t zappyExcess = 128 + ((640UL * sweep) >> 8); // 1.5x to 4x.
  uint16_t excess = hollowExcess + ((uint32_t)(zappyExcess - hollowExcess) * voiceBlend >> 8);
  uint16_t ratioQ8 = 256 + excess;
  // Slew at one-eighth scale so a resonant step beyond one cycle per sample
  // stays representable. Expand it with unsigned wrap at the phase accumulator.
  uint32_t target = (pitchStepTarget >> 11) * ratioQ8;
  resonanceSlew = phaseSlew(target, resonanceStep);
}

void updateEcho() {
  static uint8_t tick;
  static uint32_t targetStep;
  static int32_t glideStep;
  static uint8_t glideRemaining;
  if (tick == 0) {
    if (echoDelay < echoDelayTarget) {
      ++echoDelay;
    } else if (echoDelay > echoDelayTarget) {
      --echoDelay;
    }

    // Like the optotheremin looper, store the note/control pitch before effects.
    uint32_t sourcePitchQ4 = tunedPitchMode ? glideTargetQ4 : basePitchQ4;
    echoHistory[echoWrite] = (sourcePitchQ4 + 1) >> 1;
    uint8_t delay = min(echoDelay, echoCount);
    uint8_t tap = (echoWrite + echoBufferSize - delay) & (echoBufferSize - 1);
    uint32_t nextTarget = (uint32_t)echoHistory[tap] << 15;
    echoWrite = (echoWrite + 1) & (echoBufferSize - 1);
    if (echoCount < echoBufferSize - 1) {
      ++echoCount;
    }
    if (nextTarget != targetStep) {
      targetStep = nextTarget;
      int32_t distance = (int32_t)targetStep - (int32_t)echoStep;
      glideStep = distance / tunedGlideTicks;
      glideRemaining = tunedGlideTicks;
    }
  }
  tick = (tick + 1) & (echoControlDivider - 1);

  // Retune with portamento and preserve oscillator phase between notes.
  if (!echoMix || glideRemaining == 1) {
    echoStep = targetStep;
    glideRemaining = 0;
  } else if (glideRemaining) {
    echoStep += glideStep;
    --glideRemaining;
  }

  uint8_t nextMix = echoMix;
  if (echoEnabled && nextMix < maximumEchoMix) {
    ++nextMix;
  } else if (!echoEnabled && nextMix) {
    --nextMix;
  }
  echoGain = echoMix * samplesPerTick;
  echoGainStep = (int8_t)nextMix - (int8_t)echoMix;
  echoMix = nextMix;
}

void updateControl() {
  pollControls();
  uint32_t pitchStepTarget = updatePitch();
  updateTremolo();
  updatePhaseDistortion(pitchStepTarget);
  updateEcho();
  updateLeds();
}

int updateAudio() {
  uint32_t previousPhase = carrierPhase;
  carrierStep += carrierSlew;
  carrierPhase += carrierStep;
  int16_t sample = waveSample(SIN2048_DATA, carrierPhase);

  resonanceStep += resonanceSlew;
  if (phaseMix) {
    if (carrierPhase < previousPhase) {
      resonancePhase = 0;
    } else {
      resonancePhase += resonanceStep << 3;
    }
    // The descending optotheremin window takes the PD signal to zero at sync.
    uint8_t window = 255 - (carrierPhase >> 24);
    int16_t wet = ((int16_t)waveSample(SIN2048_DATA, resonancePhase) * window) >> 8;
    sample = (sample * (256 - (int16_t)phaseMix) + wet * (int16_t)phaseMix) >> 8;
  }

  if (echoGain || echoGainStep) {
    echoGain += echoGainStep;
    echoPhase += echoStep;
    int16_t echo = waveSample(SIN2048_DATA, echoPhase);
    sample += ((echo - sample) * (echoGain >> 6)) >> 8;
  }

  audioGain += audioGainStep;
  return (sample * (audioGain >> 6)) >> 8;
}

void loop() {
  audioHook();
}
