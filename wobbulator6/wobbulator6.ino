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
constexpr uint16_t maximumTremoloRateQ10 = 30 * oneHz;
// Off thresholds allow reversed pots to stop short of the ADC rail.
constexpr uint16_t potOffThreshold = 24;
constexpr uint16_t potOnThreshold = 32;
constexpr uint8_t delayHistorySize = 8;
constexpr uint16_t minimumDelayQ8 = 66; // 1 ms at 256 control ticks per second.
constexpr uint16_t maximumDelayQ8 = 1638; // 25 ms.
constexpr uint8_t maximumDelayMix = 102; // 40 percent in Q8.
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
struct DelayFrame {
  uint32_t pitchStep;
  uint16_t tremGain;
};

DelayFrame delayHistory[delayHistorySize];
uint8_t delayWrite;
uint16_t delayTimeQ8 = minimumDelayQ8;
uint16_t delayTargetQ8 = minimumDelayQ8;
uint32_t echoPhase, echoStep;
int32_t echoSlew;
int16_t echoTremGain, echoTremGainStep;

uint8_t delayMix;
int16_t delayGain;
int8_t delayGainStep;
bool delayEnabled, pitchEnabled;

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

uint16_t readPot(uint8_t pin) {
  return 1023 - mozziAnalogRead<10>(pin);
}

uint16_t mapDelayTimeQ8(uint16_t position) {
  position = max(position, potOnThreshold);
  return minimumDelayQ8 +
      (uint32_t)(position - potOnThreshold) * (maximumDelayQ8 - minimumDelayQ8) /
          (1023 - potOnThreshold);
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
      uint16_t reading = readPot(A0);
      bool enabled = phaseEnabled ? reading > potOffThreshold : reading >= potOnThreshold;
      if (enabled && !phaseEnabled) {
        phaseLfoPhase = 0;
        phaseLfoStep = 0;
      }
      phaseEnabled = enabled;
      uint16_t position = enabled ?
          (uint32_t)(reading - potOffThreshold) * 1023 / (1023 - potOffThreshold) : 0;
      phaseLfoTarget = (uint32_t)potRate(position, 0, maximumLfoRateQ10) << 14;
      break;
    }
    case 2: {
      uint16_t reading = readPot(A2);
      pitchEnabled = pitchEnabled ? reading > potOffThreshold : reading >= potOnThreshold;
      if (!pitchEnabled) {
        pitchStep = 0;
        pitchPhase = 0;
      } else {
        uint16_t position = (uint32_t)(max(reading, potOnThreshold) - potOnThreshold) * 1023 /
            (1023 - potOnThreshold);
        pitchStep = (uint32_t)potRate(position, (oneHz + 5) / 10, maximumLfoRateQ10) << 14;
        pitchAmountQ8 = ((uint32_t)position * 256 + 511) / 1023;
      }
      break;
    }
    case 3: {
      static bool pollDelay;
      pollDelay = !pollDelay;
      if (pollDelay) {
        static uint16_t lastDelayReading;
        uint16_t reading = readPot(A1);
        bool wasEnabled = delayEnabled;
        delayEnabled = wasEnabled ? reading > potOffThreshold : reading >= potOnThreshold;
        if (delayEnabled && (!wasEnabled || reading == 1023 ||
                            abs((int)reading - (int)lastDelayReading) >= 4)) {
          lastDelayReading = reading;
          delayTargetQ8 = mapDelayTimeQ8(reading);
        }
        break;
      }
      uint16_t reading = readPot(A3);
      bool enabled = tremEnabled ? reading > potOffThreshold : reading >= potOnThreshold;
      if (enabled != tremEnabled) {
        tremEnabled = enabled;
        if (enabled) {
          tremPhase = 0;
          tremStep = 0;
        }
        tremStartGain = tremGain;
        tremFade = 0;
      }
      uint16_t position = enabled ?
          (uint32_t)(reading - potOffThreshold) * 1023 / (1023 - potOffThreshold) : 0;
      tremTarget = (uint32_t)potRate(position, 0, maximumTremoloRateQ10) << 14;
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
  if (!tremEnabled || ((tremPhase >> 24) & upperHalf)) {
    leds |= _BV(PD4);
  }
  if (!phaseEnabled || ((phaseLfoPhase >> 24) & upperHalf)) {
    leds |= _BV(PD5);
  }
  if (!delayEnabled) {
    leds |= _BV(PD6);
  }
  if (!pitchEnabled || ((pitchPhase >> 24) & upperHalf)) {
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

void updateDelay(uint32_t pitchStepTarget) {
  constexpr uint8_t mask = delayHistorySize - 1;
  delayHistory[delayWrite] = {pitchStepTarget, (uint16_t)tremGain};
  if (delayEnabled || delayMix) {
    int16_t difference = (int16_t)delayTargetQ8 - (int16_t)delayTimeQ8;
    delayTimeQ8 += (difference > -8 && difference < 8) ? difference : difference / 8;

    uint8_t tap = (delayWrite - (delayTimeQ8 >> 8)) & mask;
    uint8_t fraction = delayTimeQ8;
    const DelayFrame& newer = delayHistory[tap];
    const DelayFrame& older = delayHistory[(tap - 1) & mask];
    uint32_t pitch = newer.pitchStep;
    // Scale before multiplying to keep the phase-step interpolation in 32 bits.
    if (older.pitchStep >= pitch) {
      pitch += ((older.pitchStep - pitch) >> 8) * fraction;
    } else {
      pitch -= ((pitch - older.pitchStep) >> 8) * fraction;
    }
    int16_t gainDifference = (int16_t)older.tremGain - (int16_t)newer.tremGain;
    int16_t gain = (int16_t)newer.tremGain + ((int32_t)gainDifference * fraction >> 8);
    echoSlew = phaseSlew(pitch, echoStep);
    echoTremGainStep = gain - (echoTremGain >> 6);
  }
  delayWrite = (delayWrite + 1) & mask;

  uint8_t nextMix = delayMix;
  if (delayEnabled && nextMix < maximumDelayMix) {
    nextMix = min(maximumDelayMix, (uint8_t)(nextMix + 2));
  } else if (!delayEnabled && nextMix) {
    nextMix -= min(nextMix, (uint8_t)2);
  }
  delayGain = delayMix * samplesPerTick;
  delayGainStep = (int8_t)nextMix - (int8_t)delayMix;
  delayMix = nextMix;
}

void updateControl() {
  pollControls();
  uint32_t pitchStepTarget = updatePitch();
  updateTremolo();
  updatePhaseDistortion(pitchStepTarget);
  updateDelay(pitchStepTarget);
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

  audioGain += audioGainStep;
  sample = (sample * (audioGain >> 6)) >> 8;

  if (delayGain || delayGainStep) {
    delayGain += delayGainStep;
    echoStep += echoSlew;
    echoPhase += echoStep;
    echoTremGain += echoTremGainStep;
    int16_t echo = waveSample(SIN2048_DATA, echoPhase);
    echo = (echo * (echoTremGain >> 6)) >> 8;
    sample += ((echo - sample) * (delayGain >> 6)) >> 8;
  }
  return sample;
}

void loop() {
  audioHook();
}
