#include <math.h>
#include <stdint.h>



const float SAMPLE_RATE = 31250.0f;
const int BUFFER_SIZE = 128;

// Arduino Nano 33 BLE Rev2 pin mappings:
// D2 = P1.11, D3 = P1.12, D4 = P1.15
const uint32_t I2S_BCLK = 32 + 11;
const uint32_t I2S_LRC  = 32 + 12;
const uint32_t I2S_DIN  = 32 + 15;

// Two buffers in RAM for EasyDMA.
// Each 32-bit word holds left and right
// 16-bit audio samples.
alignas(4) uint32_t audioBuffers[2][BUFFER_SIZE];

bool firstBufferEvent = true;
int nextBuffer = 0;
volatile unsigned long bufferCount = 0;
unsigned long lastPrint = 0;


const int potPins[4] = {A1, A2, A3, A6};
const int volumePin = A0;

volatile float amplitudes[4] = {0, 0, 0, 0};

volatile float masterVolume = 0.0f;
float smoothedVolume = 0.0f;

unsigned long lastPotRead = 0;



// To add a button, add its pin to buttonPins
// and its note to buttonFrequencies, in the
// same position. Wire each button from its
// pin to GND.
const int buttonPins[] = {5, 6};

const float buttonFrequencies[] = {
  440.00f,  // D5 = A4
  261.63f   // D6 = C4 (middle C)
};

const int NUM_BUTTONS =
    sizeof(buttonPins) / sizeof(buttonPins[0]);

static_assert(
    sizeof(buttonFrequencies) / sizeof(float) ==
        NUM_BUTTONS,
    "Each button needs one pin and one frequency");

const unsigned long DEBOUNCE_MS = 10;

bool buttonPressed[NUM_BUTTONS] = {};
unsigned long lastButtonChange[NUM_BUTTONS] = {};


float detuneAmount = 1.005f;

float vibratoPhase = 0.0f;
float vibratoRate = 5.0f;
float vibratoDepth = 0.004f;



enum EnvelopeState {
  IDLE, ATTACK, DECAY, SUSTAIN, RELEASE
};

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


// Pick the voice for a new note.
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

// ======================================
// GENERATE ONE SAMPLE OF ONE VOICE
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

// ======================================
// GENERATE ONE AUDIO SAMPLE
// ======================================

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




void fillAudioBuffer(int index) {

  for (int i = 0; i < BUFFER_SIZE; i++) {

    int16_t sample = generateAudioSample();


    uint16_t bits = (uint16_t)sample;

    audioBuffers[index][i] =
        ((uint32_t)bits << 16) | bits;
  }
}


void onI2SInterrupt() {


  if (NRF_I2S->EVENTS_TXPTRUPD) {

    NRF_I2S->EVENTS_TXPTRUPD = 0;
    (void)NRF_I2S->EVENTS_TXPTRUPD;

    if (firstBufferEvent) {

 
      NRF_I2S->TXD.PTR =
          (uint32_t)audioBuffers[1];

      firstBufferEvent = false;
      nextBuffer = 0;

    } else {
      fillAudioBuffer(nextBuffer);

      NRF_I2S->TXD.PTR =
          (uint32_t)audioBuffers[nextBuffer];

      nextBuffer ^= 1;
      bufferCount++;
    }
  }
}


void setupI2S() {

  pinMode(2, OUTPUT);
  pinMode(3, OUTPUT);
  pinMode(4, OUTPUT);

  digitalWrite(2, LOW);
  digitalWrite(3, LOW);
  digitalWrite(4, LOW);

  NRF_I2S->ENABLE = 0;

  // Master mode, transmit only.
  NRF_I2S->CONFIG.MODE =
      I2S_CONFIG_MODE_MODE_Master;

  NRF_I2S->CONFIG.TXEN =
      I2S_CONFIG_TXEN_TXEN_Enabled;

  NRF_I2S->CONFIG.RXEN =
      I2S_CONFIG_RXEN_RXEN_Disabled;

  NRF_I2S->CONFIG.MCKEN =
      I2S_CONFIG_MCKEN_MCKEN_Enabled;

  // 4 MHz / 128 = 31,250 Hz.
  NRF_I2S->CONFIG.MCKFREQ =
      I2S_CONFIG_MCKFREQ_MCKFREQ_32MDIV8;

  NRF_I2S->CONFIG.RATIO =
      I2S_CONFIG_RATIO_RATIO_128X;

  NRF_I2S->CONFIG.SWIDTH =
      I2S_CONFIG_SWIDTH_SWIDTH_16Bit;

  NRF_I2S->CONFIG.ALIGN =
      I2S_CONFIG_ALIGN_ALIGN_Left;

  NRF_I2S->CONFIG.FORMAT =
      I2S_CONFIG_FORMAT_FORMAT_I2S;

  NRF_I2S->CONFIG.CHANNELS =
      I2S_CONFIG_CHANNELS_CHANNELS_Stereo;

  // No external master-clock connection.
  NRF_I2S->PSEL.MCK = 0xFFFFFFFF;
  NRF_I2S->PSEL.SDIN = 0xFFFFFFFF;

  // I2S pin routing.
  NRF_I2S->PSEL.SCK = I2S_BCLK;
  NRF_I2S->PSEL.LRCK = I2S_LRC;
  NRF_I2S->PSEL.SDOUT = I2S_DIN;

  // 128 stereo sample frames = 128 words.
  NRF_I2S->RXTXD.MAXCNT = BUFFER_SIZE;

  NRF_I2S->TXD.PTR =
      (uint32_t)audioBuffers[0];

  NRF_I2S->EVENTS_TXPTRUPD = 0;

  // Run onI2SInterrupt() on each buffer event.
  NVIC_SetVector(I2S_IRQn, (uint32_t)onI2SInterrupt);
  NVIC_SetPriority(I2S_IRQn, 7);
  NRF_I2S->INTENSET = I2S_INTENSET_TXPTRUPD_Msk;
  NVIC_EnableIRQ(I2S_IRQn);

  NRF_I2S->ENABLE = 1;


  NRF_I2S->TASKS_START = 1;
}


void setup() {
  Serial.begin(115200);
  analogReadResolution(10);

  readControls();

  for (int i = 0; i < NUM_BUTTONS; i++) {
    pinMode(buttonPins[i], INPUT_PULLUP);
  }

  // Prepare both buffers.
  fillAudioBuffer(0);
  fillAudioBuffer(1);

  setupI2S();

  lastPotRead = millis();
  lastPrint = millis();

  Serial.println("I2S synthesizer started");
}


void loop() {

  readButtons();

  if (millis() - lastPotRead >= 10) {
    readControls();
    lastPotRead = millis();
  }

  if (millis() - lastPrint >= 1000) {

    Serial.print("Buffers queued: ");
    Serial.println(bufferCount);

    bufferCount = 0;
    lastPrint = millis();
  }
}