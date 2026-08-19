/*
  ADS1256 SPI diagnostic for Arduino Uno.

  Wiring for Arduino Uno:
    ADS1256 VCC / 5V    -> Uno 5V
    ADS1256 GND         -> Uno GND
    ADS1256 SCLK        -> Uno D13
    ADS1256 DOUT / MISO -> Uno D12
    ADS1256 DIN / MOSI  -> Uno D11
    ADS1256 CS          -> Uno D10
    ADS1256 DRDY        -> Uno D9

  Important:
    - Disconnect the STM32/Nucleo SPI wires while running this test.
    - If the ADS board exposes RESET/RST or PDWN/PWDN pins, make sure they are high
      unless your module already pulls them up.
    - Open Serial Monitor or the Python monitor at 115200 baud.
    - This version uses SPI mode 1 only. Your first Uno test showed mode 1
      produced plausible ADS1256 register values.
*/

#include <SPI.h>

static const uint8_t ADS_CS_PIN = 10;
static const uint8_t ADS_DRDY_PIN = 9;

static const uint8_t ADS_CMD_WAKEUP = 0x00;
static const uint8_t ADS_CMD_RDATA = 0x01;
static const uint8_t ADS_CMD_RREG = 0x10;
static const uint8_t ADS_CMD_SDATAC = 0x0F;
static const uint8_t ADS_CMD_RESET = 0xFE;

static const uint8_t ADS_REG_STATUS = 0x00;
static const uint8_t ADS_REG_MUX = 0x01;
static const uint8_t ADS_REG_ADCON = 0x02;
static const uint8_t ADS_REG_DRATE = 0x03;

SPISettings adsSpi(500000, MSBFIRST, SPI_MODE1);

void csLow() {
  digitalWrite(ADS_CS_PIN, LOW);
}

void csHigh() {
  digitalWrite(ADS_CS_PIN, HIGH);
}

void adsCommand(uint8_t command) {
  SPI.beginTransaction(adsSpi);
  csLow();
  delayMicroseconds(2);
  SPI.transfer(command);
  delayMicroseconds(8);
  csHigh();
  SPI.endTransaction();
}

uint8_t adsReadReg(uint8_t reg) {
  uint8_t value;

  SPI.beginTransaction(adsSpi);
  csLow();
  delayMicroseconds(2);
  SPI.transfer(ADS_CMD_RREG | (reg & 0x0F));
  SPI.transfer(0x00);
  delayMicroseconds(20);
  value = SPI.transfer(0xFF);
  delayMicroseconds(2);
  csHigh();
  SPI.endTransaction();

  return value;
}

long adsReadDataRaw() {
  uint32_t raw = 0;

  SPI.beginTransaction(adsSpi);
  csLow();
  delayMicroseconds(2);
  SPI.transfer(ADS_CMD_RDATA);
  delayMicroseconds(20);
  raw |= ((uint32_t)SPI.transfer(0xFF)) << 16;
  raw |= ((uint32_t)SPI.transfer(0xFF)) << 8;
  raw |= ((uint32_t)SPI.transfer(0xFF));
  delayMicroseconds(2);
  csHigh();
  SPI.endTransaction();

  if (raw & 0x800000UL) {
    raw |= 0xFF000000UL;
  }

  return (long)raw;
}

void printHex2(uint8_t value) {
  Serial.print("0x");
  if (value < 0x10) {
    Serial.print('0');
  }
  Serial.print(value, HEX);
}

void printAdsRead() {
  uint8_t status = adsReadReg(ADS_REG_STATUS);
  uint8_t mux = adsReadReg(ADS_REG_MUX);
  uint8_t adcon = adsReadReg(ADS_REG_ADCON);
  uint8_t drate = adsReadReg(ADS_REG_DRATE);
  long raw = adsReadDataRaw();

  Serial.print("STATUS=");
  printHex2(status);
  Serial.print(' ');
  Serial.print("MUX=");
  printHex2(mux);
  Serial.print(' ');
  Serial.print("ADCON=");
  printHex2(adcon);
  Serial.print(' ');
  Serial.print("DRATE=");
  printHex2(drate);
  Serial.print(' ');
  Serial.print("RAW=");
  Serial.print(raw);
}

void setup() {
  pinMode(ADS_CS_PIN, OUTPUT);
  pinMode(ADS_DRDY_PIN, INPUT);
  csHigh();

  Serial.begin(115200);
  while (!Serial) {
    ;
  }

  SPI.begin();

  Serial.println("ADS1256 Arduino Uno SPI diagnostic");
  Serial.println("UNO wiring: SCLK=D13 MISO/DOUT=D12 MOSI/DIN=D11 CS=D10 DRDY=D9");
  Serial.println("SPI mode: MODE1 only");
  Serial.println("Disconnect STM32/Nucleo SPI wires during this test.");

  delay(250);

  adsCommand(ADS_CMD_RESET);
  delay(5);
  adsCommand(ADS_CMD_SDATAC);
  delay(5);
}

void loop() {
  int drdy = digitalRead(ADS_DRDY_PIN);

  Serial.print("DRDY=");
  Serial.print(drdy);
  Serial.print(" | ");

  printAdsRead();
  Serial.println();

  delay(500);
}
