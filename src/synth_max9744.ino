#include <math.h>
#include <stdint.h>

const int buttonPins[] = {5, 6, 7, 8};

const float buttonFrequencies[] = {
  440.00f, 
  261.63f,  
  329.63f, 
  392.00f  
};

// ======================================
// PWM "DAC" AUDIO SETTINGS
// ======================================

// 16 MHz / 512 counts = 31.25 kHz PWM carrier.
// Each sample is held for 2 PWM periods -> 15,625 Hz sample rate.
const float SAMPLE_RATE = 15625.0f;
const int   BUFFER_SIZE = 128;
const uint16_t PWM_TOP  = 512;          // ~9-bit resolution

// Audio out on D4 (P1.15), the pin that used to be I2S DIN.
const uint32_t PWM_OUT_PIN = 32 + 15;

// Each 16-bit word = one PWM compare value (bit 15 = polarity, left 0).
alignas(4) uint16_t audioBuffers[2][BUFFER_SIZE];

bool firstBufferEvent = true;
int nextBuffer = 0;
volatile unsigned long bufferCount = 0;
unsigned long lastPrint = 0;
const int NUM_BUTTONS = 4;

// ======================================
// POTENTIOMETERS
// ======================================

const int potPins[4] = {A1, A2, A3, A6};
const int volumePin = A0;

volatile float amplitudes[4] = {0, 0, 0, 0};

volatile float masterVolume = 0.0f;
float smoothedVolume = 0.0f;

unsigned long lastPotRead = 0;
const unsigned long DEBOUNCE_MS = 10;

bool buttonPressed[NUM_BUTTONS] = {};
unsigned long lastButtonChange[NUM_BUTTONS] = {};


float detuneAmount = 1.005f;

float vibratoPhase = 0.0f;
float vibratoRate = 5.0f;
float vibratoDepth = 0.004f;

// ======================================
// OSCILLATORS
// ======================================

const float FREQUENCY = 440.0f;

float phase = 0.0f;
float detunedPhase = 0.0f;


// ======================================
// ADSR
// ======================================

enum EnvelopeState {
  IDLE, ATTACK, DECAY, SUSTAIN, RELEASE
};

EnvelopeState envelopeState = IDLE;

volatile float envelope = 0.0f;
float releaseStart = 0.0f;

float attackTime = 0.10f;
float decayTime = 0.20f;
float sustainLevel = 0.60f;
float releaseTime = 0.30f;

// Most notes that can sound at once.
const int NUM_VOICES = 4;

// Each voice is one note with its own
// oscillators, envelope and filter.
struct Voice {
  float frequency = 440.0f;

  float phase = 0.0f;
  float detunedPhase = 0.0f;

  volatile EnvelopeState envelopeState = IDLE;
  volatile float envelope = 0.0f;
  float releaseStart = 0.0f;

  float filteredValue = 0.0f;
  volatile float filterAlpha = 0.2f;
};

Voice voices[NUM_VOICES];

// ======================================
// FILTER
// ======================================

float filteredValue = 0.0f;
volatile float filterAlpha = 0.2f;

// ======================================
// WAVEFORM FUNCTIONS
// ======================================

float sinWave(float p) {
  return sinf(2.0f * (float)PI * p);
}

float squareWave(float p) {
  return p < 0.5f ? 1.0f : -1.0f;
}

float triangleWave(float p) {
  return 1.0f - 4.0f * fabsf(p - 0.5f);
}

float sawWave(float p) {
  return 2.0f * p - 1.0f;
}

// ======================================
// ADSR FUNCTIONS
// ======================================

int findVoice(float frequency) {

  // Reuse the voice already playing this note.
  for (int v = 0; v < NUM_VOICES; v++) {
    if (voices[v].envelopeState != IDLE &&
        voices[v].frequency == frequency) {
      return v;
    }
  }

  // Otherwise use a free voice.
  for (int v = 0; v < NUM_VOICES; v++) {
    if (voices[v].envelopeState == IDLE) {
      return v;
    }
  }

  // All busy: take the quietest voice.
  int quietest = 0;
  for (int v = 1; v < NUM_VOICES; v++) {
    if (voices[v].envelope <
        voices[quietest].envelope) {
      quietest = v;
    }
  }
  return quietest;
}

void noteOn(float frequency) {

  // Pause the audio interrupt while
  // the voice is being changed.
  noInterrupts();

  int v = findVoice(frequency);
  voices[v].frequency = frequency;

  // The attack starts from the current level,
  // so a reused voice does not click.
  voices[v].envelopeState = ATTACK;

  interrupts();
}

void noteOff(float frequency) {

  noInterrupts();

  for (int v = 0; v < NUM_VOICES; v++) {
    if (voices[v].frequency == frequency &&
        voices[v].envelopeState != IDLE) {
      voices[v].releaseStart = voices[v].envelope;
      voices[v].envelopeState = RELEASE;
    }
  }

  interrupts();
}

void updateEnvelope(Voice &voice) {
  switch (voice.envelopeState) {

     case IDLE:
      voice.envelope = 0.0f;
      break;

    case ATTACK:
      voice.envelope +=
          1.0f / (attackTime * SAMPLE_RATE);

      if (voice.envelope >= 1.0f) {
        voice.envelope = 1.0f;
        voice.envelopeState = DECAY;
      }
      break;

     case DECAY:
      voice.envelope -=
          (1.0f - sustainLevel) /
          (decayTime * SAMPLE_RATE);

      if (voice.envelope <= sustainLevel) {
        voice.envelope = sustainLevel;
        voice.envelopeState = SUSTAIN;
      }
      break;

    case SUSTAIN:
      voice.envelope = sustainLevel;
      break;

    case RELEASE:
      voice.envelope -= voice.releaseStart /
        (releaseTime * SAMPLE_RATE);

      if (voice.envelope <= 0.0f) {
        voice.envelope = 0.0f;
        voice.envelopeState = IDLE;
      }
      break;
  }
}

// ======================================
// READ POTENTIOMETERS
// ======================================

void readControls() {
  for (int i = 0; i < 4; i++) {
    // Smoothed to reduce knob noise.
    amplitudes[i] += 0.1f *
        (analogRead(potPins[i]) / 1023.0f - amplitudes[i]);
  }

  // Master volume OUTSIDE the for loop
  masterVolume =
      analogRead(volumePin) / 1023.0f;


  // Update filter coefficients only
  // during control updates.
  for (int v = 0; v < NUM_VOICES; v++) {
    float currentCutoff =
        200.0f + 1200.0f * voices[v].envelope;


   voices[v].filterAlpha = 1.0f - expf(
        -2.0f * (float)PI * currentCutoff / SAMPLE_RATE
    );
  }
}

// ======================================
// GENERATE ONE AUDIO SAMPLE
// ======================================
float generateVoiceSample(Voice &voice, float vibrato) {

  float sine = sinWave(voice.phase);
  float square = squareWave(voice.phase);
  float triangle = triangleWave(voice.phase);

  float saw = 0.5f * (
      sawWave(voice.phase) +
      sawWave(voice.detunedPhase)
  );

  // Mix four waveforms.
  float sample =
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
    sample /= totalAmplitude;
  }

  // Apply ADSR.
  updateEnvelope(voice);
  sample *= voice.envelope;

  // Apply low-pass filter.
  voice.filteredValue +=
      voice.filterAlpha * (sample - voice.filteredValue);

  // Vibrato.
  float currentFrequency =
      voice.frequency *
      (1.0f + vibratoDepth * vibrato);

  voice.phase += currentFrequency / SAMPLE_RATE;

  if (voice.phase >= 1.0f) {
    voice.phase -= 1.0f;
  }

  voice.detunedPhase +=
      currentFrequency *
      detuneAmount / SAMPLE_RATE;

  if (voice.detunedPhase >= 1.0f) {
    voice.detunedPhase -= 1.0f;
  }

  return voice.filteredValue;
}

int16_t generateAudioSample() {

  // All voices share one vibrato.
  float vibrato =
      sinf(2.0f * (float)PI * vibratoPhase);

  vibratoPhase += vibratoRate / SAMPLE_RATE;

  if (vibratoPhase >= 1.0f) {
    vibratoPhase -= 1.0f;
  }


  float sample = 0.0f;

  for (int v = 0; v < NUM_VOICES; v++) {
    if (voices[v].envelopeState != IDLE) {
      sample += generateVoiceSample(voices[v], vibrato);
    }
  }


  smoothedVolume +=
      0.001f * (masterVolume - smoothedVolume);

  sample *= smoothedVolume;

  float scaled = sample * 12000.0f;

  scaled = constrain(
      scaled, -32768.0f, 32767.0f
  );

  return (int16_t)scaled;
}

// ======================================
// FILL ONE I2S BUFFER
// ======================================

void fillAudioBuffer(int index) {

  for (int i = 0; i < BUFFER_SIZE; i++) {

    int16_t sample = generateAudioSample();


    uint16_t bits = (uint16_t)sample;

    audioBuffers[index][i] = (uint16_t)(PWM_TOP / 2 + sample / 128);
  }
}

// Fires when each sequence starts playing.
// The *other* buffer is free, so refill it.
void onPWMInterrupt() {
  if (NRF_PWM3->EVENTS_SEQSTARTED[0]) {
    NRF_PWM3->EVENTS_SEQSTARTED[0] = 0;
    (void)NRF_PWM3->EVENTS_SEQSTARTED[0];
    fillAudioBuffer(1);
    bufferCount++;
  }
  if (NRF_PWM3->EVENTS_SEQSTARTED[1]) {
    NRF_PWM3->EVENTS_SEQSTARTED[1] = 0;
    (void)NRF_PWM3->EVENTS_SEQSTARTED[1];
    fillAudioBuffer(0);
    bufferCount++;
  }
}

void setupPWM() {
  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);

  NRF_PWM3->ENABLE = 0;

  NRF_PWM3->PSEL.OUT[0] = PWM_OUT_PIN;
  NRF_PWM3->PSEL.OUT[1] = 0xFFFFFFFF;
  NRF_PWM3->PSEL.OUT[2] = 0xFFFFFFFF;
  NRF_PWM3->PSEL.OUT[3] = 0xFFFFFFFF;

  NRF_PWM3->MODE       = PWM_MODE_UPDOWN_Up;
  NRF_PWM3->PRESCALER  = PWM_PRESCALER_PRESCALER_DIV_1;   // 16 MHz
  NRF_PWM3->COUNTERTOP = PWM_TOP;

  // One shared compare value per period, advanced by the sequence.
  NRF_PWM3->DECODER =
      (PWM_DECODER_LOAD_Common << PWM_DECODER_LOAD_Pos) |
      (PWM_DECODER_MODE_RefreshCount << PWM_DECODER_MODE_Pos);

  // Play SEQ0 then SEQ1, then restart (ping-pong between buffers).
  NRF_PWM3->LOOP = 1;
  NRF_PWM3->SHORTS = PWM_SHORTS_LOOPSDONE_SEQSTART0_Msk;

  for (int n = 0; n < 2; n++) {
    NRF_PWM3->SEQ[n].PTR      = (uint32_t)audioBuffers[n];
    NRF_PWM3->SEQ[n].CNT      = BUFFER_SIZE;  // 16-bit words
    NRF_PWM3->SEQ[n].REFRESH  = 1;            // hold each value 2 periods
    NRF_PWM3->SEQ[n].ENDDELAY = 0;
  }

  NVIC_SetVector(PWM3_IRQn, (uint32_t)onPWMInterrupt);
  NVIC_SetPriority(PWM3_IRQn, 7);
  NRF_PWM3->INTENSET = PWM_INTENSET_SEQSTARTED0_Msk |
                       PWM_INTENSET_SEQSTARTED1_Msk;
  NVIC_EnableIRQ(PWM3_IRQn);

  NRF_PWM3->ENABLE = 1;
  NRF_PWM3->TASKS_SEQSTART[0] = 1;
}

// ======================================
// SETUP
// ======================================

void setup() {
  Serial.begin(115200);
  analogReadResolution(10);

  // Read controls before generating audio.
  readControls();

  for (int i = 0; i < NUM_BUTTONS; i++) {
    pinMode(buttonPins[i], INPUT_PULLUP);
  }

  // Prepare both buffers.
  fillAudioBuffer(0);
  fillAudioBuffer(1);

  setupPWM();

  lastPotRead = millis();
  lastPrint = millis();

  Serial.println("PWM synthesizer started");
}

// ======================================
// MAIN LOOP
// ======================================

void loop() {
  readButtons();

  // Read pots outside the audio buffers.
  if (millis() - lastPotRead >= 10) {
    readControls();
    lastPotRead = millis();
  }

  // Report approximate output progress.
  if (millis() - lastPrint >= 1000) {

    Serial.print("Buffers queued: ");
    Serial.println(bufferCount);

    bufferCount = 0;
    lastPrint = millis();
  }
}

void readButtons() {
  for (int i = 0; i < NUM_BUTTONS; i++) {

    // Pressed buttons connect the pin to GND.
    bool pressed = digitalRead(buttonPins[i]) == LOW;

    if (pressed != buttonPressed[i] &&
        millis() - lastButtonChange[i] >= DEBOUNCE_MS) {

      buttonPressed[i] = pressed;
      lastButtonChange[i] = millis();

      if (pressed) {
        noteOn(buttonFrequencies[i]);
      } else {
        noteOff(buttonFrequencies[i]);
      }
    }
  }
}