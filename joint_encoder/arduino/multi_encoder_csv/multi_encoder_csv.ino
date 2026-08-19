/*
  DexUMI analog encoder CSV tester

  Defaults to 6 channels for Arduino Uno/Nano: A0-A5.
  For an Arduino Mega and 12 encoders, set CHANNEL_COUNT to 12.
*/

const uint8_t CHANNEL_COUNT = 6;
const uint8_t ANALOG_PINS[CHANNEL_COUNT] = {
  A0, A1, A2, A3, A4, A5
  // For Arduino Mega 12-channel testing, use:
  // A0, A1, A2, A3, A4, A5, A6, A7, A8, A9, A10, A11
};

const uint16_t SAMPLE_COUNT = 10;
const uint16_t SAMPLE_DELAY_US = 300;
const uint32_t PRINT_INTERVAL_MS = 50;

// Use 5.0 for Uno/Nano/Mega powered from USB. Change if using a different analog reference.
const float ADC_REFERENCE_VOLTS = 5.0;
const float ADC_MAX_COUNT = 1023.0;

float readAveragedRaw(uint8_t analogPin) {
  uint32_t sum = 0;

  for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {
    sum += analogRead(analogPin);
    delayMicroseconds(SAMPLE_DELAY_US);
  }

  return sum / float(SAMPLE_COUNT);
}

void printHeader() {
  Serial.print("millis");
  for (uint8_t channel = 0; channel < CHANNEL_COUNT; channel++) {
    Serial.print(",raw");
    Serial.print(channel + 1);
  }
  for (uint8_t channel = 0; channel < CHANNEL_COUNT; channel++) {
    Serial.print(",voltage");
    Serial.print(channel + 1);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // Wait for USB serial on boards that need it.
  }

  printHeader();
}

void loop() {
  float rawValues[CHANNEL_COUNT];

  for (uint8_t channel = 0; channel < CHANNEL_COUNT; channel++) {
    rawValues[channel] = readAveragedRaw(ANALOG_PINS[channel]);
  }

  Serial.print(millis());

  for (uint8_t channel = 0; channel < CHANNEL_COUNT; channel++) {
    Serial.print(",");
    Serial.print(rawValues[channel], 2);
  }

  for (uint8_t channel = 0; channel < CHANNEL_COUNT; channel++) {
    float voltage = rawValues[channel] * ADC_REFERENCE_VOLTS / ADC_MAX_COUNT;
    Serial.print(",");
    Serial.print(voltage, 4);
  }

  Serial.println();
  delay(PRINT_INTERVAL_MS);
}

