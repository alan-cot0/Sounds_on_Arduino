
#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <math.h>

Adafruit_MCP4725 dac;

// Audio settings
const float FREQUENCY = 440.0f;
const float SAMPLE_RATE = 3500.0f;
const unsigned long SAMPLE_INTERVAL = 286;

// Potentiometers
// A4 and A5 are reserved for I2C
const int potPins[4] = {A1, A2, A3, A6};

float amplitudes[4] = {0, 0, 0, 0};

// Timing
unsigned long lastSample = 0;
unsigned long lastPotRead = 0;
unsigned long lastPrint = 0;

// Oscillator state
float phase = 0.0f;
float waveValue = 0.0f;

// Filter state
float filteredValue = 0.0f;
float cutoff = 1000.0f;

float alpha =
    1.0f - expf(-2.0f * PI * cutoff / SAMPLE_RATE);


unsigned long sampleCount = 0;

float vibratoPhase = 0.0f;
float vibratoRate = 5.0f;    // 5 Hz wobble
float vibratoDepth = 0.004f; // 0.4% pitch change

enum EnvelopeState {
  IDLE,
  ATTACK,
  DECAY,
  SUSTAIN,
  RELEASE
};

EnvelopeState envelopeState = IDLE;

float envelope = 0.0f;

// Times in seconds
float attackTime = 0.10f;
float decayTime = 0.20f;
float sustainLevel = 0.60f;
float releaseTime = 0.30f;

float releaseStart = 0.0f;
unsigned long lastNoteChange = 0;
bool testNoteHeld = false;

float detunedPhase = 0.0f;
float detuneAmount = 1.005f;

void setup() {
  Serial.begin(115200);
  analogReadResolution(10);


  Wire.begin();

  if (!dac.begin(0x62)) {
    Serial.println("MCP4725 not found!");
    while (1) {}
  }

  Wire.setClock(400000);

  // Start DAC at midpoint (~1.65V)
  dac.setVoltage(2048, false);

  lastSample = micros();

  Serial.println("Synthesizer started");
}

void loop() {
  if (millis() - lastNoteChange >= 1000) {
    lastNoteChange = millis();

    testNoteHeld = !testNoteHeld;

    if (testNoteHeld) {
      noteOn();
    } else {
      noteOff();
    }
  }
  unsigned long now = micros();


  if (millis() - lastPotRead >= 10) {
    for (int i = 0; i < 4; i++) {
      amplitudes[i] =
          analogRead(potPins[i]) / 1023.0f;
    }

    // cutoff = 600.0f;

    // alpha = 1.0f - expf(
    //     -2.0f * PI * cutoff / SAMPLE_RATE
    // );

    lastPotRead = millis();
  }

  // Generate audio sample
  if (now - lastSample >= SAMPLE_INTERVAL) {
    lastSample += SAMPLE_INTERVAL;


    float sine = sinWave(phase);
    float square = squareWave(phase);
    float triangle = triangleWave(phase);
    float saw = 0.5f * (
        sawWave(phase) + sawWave(detunedPhase)
    );

    // Mix waveforms using pot amplitudes
    waveValue =
        amplitudes[0] * sine +
        amplitudes[1] * square +
        amplitudes[2] * triangle +
        amplitudes[3] * saw;


    float totalAmplitude =
        amplitudes[0] +
        amplitudes[1] +
        amplitudes[2] +
        amplitudes[3];

    if (totalAmplitude > 1.0f) {
      waveValue /= totalAmplitude;
    }

    updateEnvelope();
    waveValue *= envelope;
    float currentCutoff = 200.0f + 1200.0f * envelope;

    float filterAlpha = 1.0f - expf(
          -2.0f * PI * currentCutoff / SAMPLE_RATE
    );

    // Digital low-pass filter
    filteredValue +=
        filteredAlpha * (waveValue - filteredValue);

    waveValue = filteredValue;

    // Convert [-1, 1] to [0, 4095]
    int dacValue =
        2048 + (int)(2047.0f * waveValue);

    dacValue = constrain(dacValue, 0, 4095);


    dac.setVoltage(dacValue, false);


    float vibrato = sinf(2.0f * PI * vibratoPhase);

    float currentFrequency =
        FREQUENCY * (1.0f + vibratoDepth * vibrato);

    phase += currentFrequency / SAMPLE_RATE;

    detunedPhase +=
    (FREQUENCY * detuneAmount) / SAMPLE_RATE;

    if (detunedPhase >= 1.0f) {
        detunedPhase -= 1.0f;
    }

    vibratoPhase += vibratoRate / SAMPLE_RATE;

    if (vibratoPhase >= 1.0f) {
        vibratoPhase -= 1.0f;
    }

    if (phase >= 1.0f) {
      phase -= 1.0f;
    }

    sampleCount++;
  }


  if (millis() - lastPrint >= 1000) {
    Serial.print("Samples/sec: ");
    Serial.println(sampleCount);

    sampleCount = 0;
    lastPrint = millis();
  }
}

// Waveform generators

float sinWave(float phase) {
  return sinf(2.0f * PI * phase);
}

float squareWave(float phase) {
  return phase < 0.5f ? 1.0f : -1.0f;
}

float triangleWave(float phase) {
  return 1.0f - 4.0f * fabsf(phase - 0.5f);
}

float sawWave(float phase) {
  return 2.0f * phase - 1.0f;
}


void noteOn() {
  envelope = 0.0f;
  envelopeState = ATTACK;
}

void noteOff() {
  releaseStart = envelope;
  envelopeState = RELEASE;
}

void updateEnvelope() {
  switch (envelopeState) {

    case IDLE:
      envelope = 0.0f;
      break;

    case ATTACK:
      envelope += 1.0f / (attackTime * SAMPLE_RATE);

      if (envelope >= 1.0f) {
        envelope = 1.0f;
        envelopeState = DECAY;
      }
      break;

    case DECAY:
      envelope -= (1.0f - sustainLevel) /
                  (decayTime * SAMPLE_RATE);

      if (envelope <= sustainLevel) {
        envelope = sustainLevel;
        envelopeState = SUSTAIN;
      }
      break;

    case SUSTAIN:
      envelope = sustainLevel;
      break;

    case RELEASE:
      envelope -= releaseStart /
                  (releaseTime * SAMPLE_RATE);

      if (envelope <= 0.0f) {
        envelope = 0.0f;
        envelopeState = IDLE;
      }
      break;
  }
}
