const uint8_t SENSOR_PIN = A0;

const uint16_t SAMPLE_COUNT = 20;
const uint16_t SAMPLE_DELAY_US = 500;
const uint32_t PRINT_INTERVAL_MS = 50;

// Use 5.0 for Uno/Nano powered from USB. Change to 3.3 if testing with a 3.3 V ADC reference.
const float ADC_REFERENCE_VOLTS = 5.0;
const float ADC_MAX_COUNT = 1023.0;

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ; // Wait for USB serial on boards that need it.
  }

  Serial.println("raw,voltage");
}

void loop() {
  uint32_t sum = 0;

  for (uint16_t i = 0; i < SAMPLE_COUNT; i++) {
    sum += analogRead(SENSOR_PIN);
    delayMicroseconds(SAMPLE_DELAY_US);
  }

  float raw = sum / float(SAMPLE_COUNT);
  float voltage = raw * ADC_REFERENCE_VOLTS / ADC_MAX_COUNT;

  Serial.print(raw, 2);
  Serial.print(",");
  Serial.println(voltage, 4);

  delay(PRINT_INTERVAL_MS);
}

