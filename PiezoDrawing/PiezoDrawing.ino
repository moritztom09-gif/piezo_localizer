
#include <SPI.h>

// ---------------- PIN CONFIGURATION ----------------

constexpr uint8_t PIN_MISO   = 0;
constexpr uint8_t PIN_CS     = 1;
constexpr uint8_t PIN_SCLK   = 2;
constexpr uint8_t PIN_CONVST = 4;
constexpr uint8_t PIN_BUSY   = 5;
constexpr uint8_t PIN_RESET  = 6;

// ---------------- ACQUISITION ----------------

constexpr uint32_t SAMPLE_RATE = 10000;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE;

constexpr uint16_t FRAMES_PER_PACKET = 16;

constexpr uint32_t SPI_CLOCK = 1000000;

// AD7606 serial interface, MSB first.
SPISettings adcSPI(SPI_CLOCK, MSBFIRST, SPI_MODE2);

struct __attribute__((packed)) PacketHeader {
  char magic[4];
  uint32_t firstSample;
  uint16_t count;
};

struct Sample {
  int16_t channel[4];
};

Sample samples[FRAMES_PER_PACKET];

uint32_t sampleNumber = 0;
uint16_t packetCount = 0;
uint32_t nextSampleTime = 0;

uint32_t lateSamples = 0;
uint32_t busyTimeouts = 0;

// ---------------- ADC CONTROL ----------------

void resetADC() {
  digitalWrite(PIN_RESET, HIGH);
  delayMicroseconds(2);
  digitalWrite(PIN_RESET, LOW);
  delayMicroseconds(10);
}

bool readADC(Sample &result) {

  // Start simultaneous conversion.
  digitalWrite(PIN_CONVST, HIGH);
  delayMicroseconds(1);
  digitalWrite(PIN_CONVST, LOW);

  // Wait for BUSY to indicate conversion has started.
  uint32_t timeout = micros() + 100;

  while (digitalRead(PIN_BUSY) == LOW) {
    if ((int32_t)(micros() - timeout) >= 0) {
      busyTimeouts++;
      return false;
    }
  }

  // Wait for conversion completion.
  timeout = micros() + 100;

  while (digitalRead(PIN_BUSY) == HIGH) {
    if ((int32_t)(micros() - timeout) >= 0) {
      busyTimeouts++;
      return false;
    }
  }

  // Read V1, V2, V3, V4 over DOUTA.
  SPI.beginTransaction(adcSPI);
  digitalWrite(PIN_CS, LOW);

  for (int i = 0; i < 4; i++) {
    result.channel[i] = (int16_t)SPI.transfer16(0x0000);
  }

  digitalWrite(PIN_CS, HIGH);
  SPI.endTransaction();

  return true;
}

// ---------------- USB PACKET TRANSFER ----------------

void sendPacket() {

  if (packetCount == 0) return;

  PacketHeader header = {
    {'A', 'D', '7', '6'},
    sampleNumber - packetCount,
    packetCount
  };

  Serial.write(
    reinterpret_cast<const uint8_t*>(&header),
    sizeof(header)
  );

  Serial.write(
    reinterpret_cast<const uint8_t*>(samples),
    packetCount * sizeof(Sample)
  );

  packetCount = 0;
}

// ---------------- SETUP ----------------

void setup() {

  pinMode(PIN_CS, OUTPUT);
  pinMode(PIN_CONVST, OUTPUT);
  pinMode(PIN_RESET, OUTPUT);
  pinMode(PIN_BUSY, INPUT);

  digitalWrite(PIN_CS, HIGH);
  digitalWrite(PIN_CONVST, LOW);
  digitalWrite(PIN_RESET, LOW);

  // Configure SPI0.
  SPI.setRX(PIN_MISO);
  SPI.setSCK(PIN_SCLK);
  SPI.setTX(-1);
  SPI.begin();

  Serial.begin(115200);

  resetADC();

  // Wait for the PC to open the USB serial port.
  uint32_t start = millis();
  while (!Serial && millis() - start < 5000) {
    delay(10);
  }

  nextSampleTime = micros();
}

// ---------------- MAIN LOOP ----------------

void loop() {

  // Maintain a nominal sampling interval.
  while ((int32_t)(micros() - nextSampleTime) < 0) {
    // Wait for next sample.
  }

  uint32_t now = micros();

  if ((int32_t)(now - nextSampleTime) > 5) {
    lateSamples++;
  }

  nextSampleTime += SAMPLE_PERIOD_US;

  if (readADC(samples[packetCount])) {
    packetCount++;
    sampleNumber++;
  }

  if (packetCount >= FRAMES_PER_PACKET) {
    sendPacket();
  }
}
