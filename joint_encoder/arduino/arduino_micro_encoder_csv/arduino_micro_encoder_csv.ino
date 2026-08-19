/*
  DexUMI Arduino Micro analog encoder CSV tester

  Board target in Arduino IDE:
    Tools > Board > Arduino AVR Boards > Arduino Micro

  Default wiring:
    - 6-channel Inspire-style test: use A0-A5.
    - 12-channel XHand-style test: use A0-A11.

  Arduino Micro notes:
    A0-A5 are the labeled analog pins.
    A6-A11 are additional analog-capable pins exposed on the Micro board.
    If your board silkscreen labels the shared pins by digital number, check the
    official Arduino Micro pinout before soldering a harness.
*/

const uint8_t CHANNEL_COUNT = 12;
const uint8_t ANALOG_PINS[CHANNEL_COUNT] = {
  A0, A1, A2, A3, A4, A5,
  A6, A7, A8, A9, A10, A11
};

const uint16_t SAMPLE_COUNT = 10;
const uint16_t SAMPLE_DELAY_US = 300;
const uint32_t PRINT_INTERVAL_MS = 50;

// Arduino Micro is normally a 5 V, 10-bit ADC board when powered by USB.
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
    ; // Arduino Micro uses native USB serial; wait for the host connection.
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

