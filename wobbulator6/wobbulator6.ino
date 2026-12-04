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
constexpr uint8_t echoBufferSize = 128;
constexpr uint8_t minimumEchoDelay = 4;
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
uint16_t pitchDepth = 256; // Semitones in Q8.
uint16_t vibratoDepthQ8;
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
uint16_t echoHistory[echoBufferSize]; // Phase increment in 0.25 Hz units.
uint8_t echoWrite;
uint8_t echoDelay = minimumEchoDelay;
uint8_t echoDelayTarget = minimumEchoDelay;
uint8_t echoMix;
bool echoEnabled;
uint32_t echoPhase, echoStep;
int32_t echoSlew;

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
  // One analog input per control tick; each input is refreshed at 64 Hz.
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
      phaseLfoTarget = (uint32_t)potRate(reading, 0, 10 * oneHz) << 14;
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
        uint16_t maximumRate = (tunedPitchMode ? 10u : 25u) * oneHz;
        pitchStep = (uint32_t)potRate(position, (oneHz + 5) / 10, maximumRate) << 14;
        vibratoDepthQ8 = ((uint32_t)position * 256 + 511) / 1023;
        pitchDepth = 256 + (uint32_t)position * (11 * 256) / 1023;
      }
      break;
    }
    case 3: {
      static bool pollEcho;
      pollEcho = !pollEcho;
      if (pollEcho) {
        uint16_t reading = mozziAnalogRead<10>(A1);
        echoEnabled = reading > 3;
        if (echoEnabled) {
          echoDelayTarget = minimumEchoDelay +
              (uint32_t)(reading - 4) * (echoBufferSize - 1 - minimumEchoDelay) / 1019UL;
        }
      }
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
  if (tunedPitchMode) {
    int32_t bipolar = (int32_t)triangle * 2 - 32768;
    int16_t semitonesQ8 = (bipolar * vibratoDepthQ8) / 32768;
    // Interpolate from unity to the pitch ratio for one semitone in each direction.
    int16_t slope = semitonesQ8 < 0 ? 1839 : 1948;
    return 32768L + (int32_t)semitonesQ8 * slope / 256;
  }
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

uint32_t updatePitch() {
  if (glideTick < tunedGlideTicks) {
    ++glideTick;
    int32_t distance = (int32_t)glideTargetQ4 - (int32_t)glideStartQ4;
    basePitchQ4 = glideStartQ4 + distance * glideTick / tunedGlideTicks;
  }
  uint32_t target = ((uint32_t)basePitchQ4 * pitchRatio()) >> 1;
  carrierSlew = ((int32_t)target - (int32_t)carrierStep) / (int16_t)samplesPerTick;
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

  // Fade the harmonically rich part across the top of the playing range.
  // Both its level and its resonance ratio taper between 1536 and 3072 Hz.
  uint16_t hz = pitchStepTarget >> 18;
  uint16_t headroom = 256;
  if (hz >= 3072) {
    headroom = 0;
  } else if (hz > 1536) {
    headroom = (3072 - hz) / 6;
  }

  uint16_t hollowMix = 51 + ((77u * phaseFade) >> 8); // Fade from 20% to 50%.
  uint16_t zappyMix = 128 + ((102u * phaseFade) >> 8); // Fade from 50% to 90%.
  uint16_t wetMix = hollowMix + ((zappyMix - hollowMix) * voiceBlend >> 8);
  phaseMix = wetMix * headroom >> 8;

  // Match the optotheremin's resonant counter, synced to the base oscillator.
  // A0 sweeps the counter's frequency ratio instead of detuning a second note.
  uint16_t hollowExcess = (154u * sweep) >> 8;
  uint16_t zappyExcess = 128 + ((410UL * sweep) >> 8);
  uint16_t excess = hollowExcess + ((uint32_t)(zappyExcess - hollowExcess) * voiceBlend >> 8);
  uint16_t ratioQ8 = 256 + ((uint32_t)excess * headroom >> 8);
  uint32_t target = (pitchStepTarget >> 8) * ratioQ8;
  resonanceSlew = ((int32_t)target - (int32_t)resonanceStep) / (int16_t)samplesPerTick;
}

void updateEcho(uint32_t pitchStepTarget) {
  // A 128 Hz pitch history keeps just under one second in 256 bytes.
  static bool storePitch;
  storePitch = !storePitch;
  if (storePitch) {
    if (echoDelay < echoDelayTarget) {
      ++echoDelay;
    } else if (echoDelay > echoDelayTarget) {
      --echoDelay;
    }

    echoHistory[echoWrite] = (pitchStepTarget + 32768UL) >> 16;
    uint8_t tap = (echoWrite + echoBufferSize - echoDelay) & (echoBufferSize - 1);
    uint32_t target = (uint32_t)echoHistory[tap] << 16;
    echoWrite = (echoWrite + 1) & (echoBufferSize - 1);
    if (echoMix) {
      echoSlew = ((int32_t)target - (int32_t)echoStep) / (2 * (int16_t)samplesPerTick);
    } else {
      echoStep = target;
      echoSlew = 0;
    }
  }

  if (echoEnabled && echoMix < maximumEchoMix) {
    ++echoMix;
  } else if (!echoEnabled && echoMix) {
    --echoMix;
  }
}

void updateControl() {
  pollControls();
  uint32_t pitchStepTarget = updatePitch();
  updateTremolo();
  updatePhaseDistortion(pitchStepTarget);
  updateEcho(pitchStepTarget);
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
      resonancePhase += resonanceStep;
    }
    // The descending optotheremin window takes the PD signal to zero at sync.
    uint8_t window = 255 - (carrierPhase >> 24);
    int16_t wet = ((int16_t)waveSample(SIN2048_DATA, resonancePhase) * window) >> 8;
    sample = (sample * (256 - (int16_t)phaseMix) + wet * (int16_t)phaseMix) >> 8;
  }

  if (echoMix) {
    echoStep += echoSlew;
    echoPhase += echoStep;
    int16_t echo = echoStep ? waveSample(SIN2048_DATA, echoPhase) : 0;
    sample = (sample * (256 - (int16_t)echoMix) + echo * (int16_t)echoMix) >> 8;
  }

  audioGain += audioGainStep;
  return (sample * (audioGain >> 6)) >> 8;
}

void loop() {
  audioHook();
}
