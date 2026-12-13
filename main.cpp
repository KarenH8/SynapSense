#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <arduinoFFT.h>

// RGB LED (active low): green while monitoring, red during an alert, blue after it clears.
// IMU: LSM6DS3TR-C at 0x6A on Wire1, powered from pin 15 (P1.08).
#define IMU_PWR 15
#define IMU_ADDR 0x6A
#define G_PER_COUNT 0.000244f   // +/-8 g
#define DPS_PER_COUNT 0.0175f   // +/-500 dps
#define SAMPLE_HZ 64
#define SAMPLE_PERIOD_US 15625  // 1,000,000 us / 64
#define WINDOW_SAMPLES 128      // 2 s window, checked every 64 samples (1 s)
#define HOP_SAMPLES 64
#define SHAKE_RMS_G 0.5f
#define ROTATION_RMS_DPS 50.0f
#define RHYTHM_LOW_HZ 2.0f
#define RHYTHM_HIGH_HZ 8.0f
#define ALERT_SCORE 8

BLEService alertService = BLEService("53594E50-0001-4B4C-8000-00805F9A34FB");
BLECharacteristic alertChr = BLECharacteristic("53594E50-0002-4B4C-8000-00805F9A34FB");
char alertText[] = "SEIZURE ALERT";

// Last 2 s of each axis, newest sample first.
int16_t accelX[WINDOW_SAMPLES];
int16_t accelY[WINDOW_SAMPLES];
int16_t accelZ[WINDOW_SAMPLES];
int16_t gyroX[WINDOW_SAMPLES];
int16_t gyroY[WINDOW_SAMPLES];
int16_t gyroZ[WINDOW_SAMPLES];
uint32_t sampleCount = 0;
uint32_t lastSampleUs;

float vReal[WINDOW_SAMPLES];
float vImag[WINDOW_SAMPLES];
float spectrum[WINDOW_SAMPLES / 2];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, WINDOW_SAMPLES, SAMPLE_HZ);

uint8_t score = 0;
bool alertActive = false;

void WriteIMU(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  Wire1.endTransmission();
}

void SetupBLE() {
  Bluefruit.autoConnLed(false);  // The blue LED is used for the cleared alert.
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("SynapSense");
  alertService.begin();
  alertChr.setProperties(CHR_PROPS_NOTIFY);
  alertChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  alertChr.setFixedLen(sizeof(alertText));
  alertChr.begin();
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(alertService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

void AddSample(int16_t *buffer, int16_t value) {
  for (int x = WINDOW_SAMPLES - 1; x >= 1; x--) {
    buffer[x] = buffer[x - 1];
  }
  buffer[0] = value;
}

void ReadIMU() {
  uint8_t data[12];
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(0x22);  // OUTX_L_G: 6 gyro bytes, then 6 accelerometer bytes
  Wire1.endTransmission(false);
  Wire1.requestFrom(IMU_ADDR, 12);
  for (int i = 0; i < 12; i++) {
    data[i] = Wire1.read();
  }
  AddSample(gyroX, (int16_t)((data[1] << 8) | data[0]));
  AddSample(gyroY, (int16_t)((data[3] << 8) | data[2]));
  AddSample(gyroZ, (int16_t)((data[5] << 8) | data[4]));
  AddSample(accelX, (int16_t)((data[7] << 8) | data[6]));
  AddSample(accelY, (int16_t)((data[9] << 8) | data[8]));
  AddSample(accelZ, (int16_t)((data[11] << 8) | data[10]));
}

// Removes the axis mean (gravity) and returns the sum of squares. For
// acceleration (useFFT true) it also adds the axis FFT to spectrum.
float AddAxis(int16_t *buffer, bool useFFT) {
  float mean = 0;
  float sumSquares = 0;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    mean += buffer[i];
  }
  mean = mean / WINDOW_SAMPLES;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    vReal[i] = buffer[i] - mean;
    vImag[i] = 0;
    sumSquares += vReal[i] * vReal[i];
  }
  if (useFFT) {
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    for (int k = 1; k < WINDOW_SAMPLES / 2; k++) {
      spectrum[k] += vReal[k] * vReal[k];
    }
  }
  return sumSquares;
}

// Each second: the score goes up for strong shaking with wrist rotation and a
// main rhythm at 2-8 Hz, and down otherwise. Alert at 8; the alert clears when it is back to 0.
void UpdateAlert() {
  float accelSquares;
  float gyroSquares;
  float shakeRms;
  float rotationRms;
  float rhythmHz;
  int peakBin = 1;

  for (int k = 0; k < WINDOW_SAMPLES / 2; k++) {
    spectrum[k] = 0;
  }
  accelSquares = AddAxis(accelX, true) + AddAxis(accelY, true) + AddAxis(accelZ, true);
  gyroSquares = AddAxis(gyroX, false) + AddAxis(gyroY, false) + AddAxis(gyroZ, false);
  for (int k = 2; k < WINDOW_SAMPLES / 2; k++) {
    if (spectrum[k] > spectrum[peakBin]) {
      peakBin = k;
    }
  }
  shakeRms = sqrt(accelSquares / WINDOW_SAMPLES) * G_PER_COUNT;
  rotationRms = sqrt(gyroSquares / WINDOW_SAMPLES) * DPS_PER_COUNT;
  rhythmHz = peakBin * (float)SAMPLE_HZ / WINDOW_SAMPLES;

  if (shakeRms >= SHAKE_RMS_G && rotationRms >= ROTATION_RMS_DPS &&
      rhythmHz >= RHYTHM_LOW_HZ && rhythmHz <= RHYTHM_HIGH_HZ) {
    if (score < ALERT_SCORE) {
      score++;
    }
  } else if (score > 0) {
    score--;
  }

  if (!alertActive && score == ALERT_SCORE) {
    alertActive = true;
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);
    digitalWrite(LED_RED, LOW);
    if (alertChr.notifyEnabled()) {
      alertChr.notify(alertText, sizeof(alertText));
    }
  } else if (alertActive && score == 0) {
    alertActive = false;
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_BLUE, LOW);
  }
}

void setup() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_BLUE, HIGH);
  digitalWrite(LED_GREEN, LOW);
  // High drive: a normal OUTPUT pin cannot power the IMU.
  pinMode(IMU_PWR, OUTPUT_H0H1);
  digitalWrite(IMU_PWR, HIGH);
  delay(50);
  Wire1.begin();
  WriteIMU(0x10, 0b01001100);  // CTRL1_XL: 104 Hz, +/-8 g
  WriteIMU(0x11, 0b01000100);  // CTRL2_G: 104 Hz, +/-500 dps
  WriteIMU(0x12, 0b01000100);  // CTRL3_C: block data update, auto-increment
  SetupBLE();
  lastSampleUs = micros();
}

void loop() {
  if (micros() - lastSampleUs >= SAMPLE_PERIOD_US) {
    lastSampleUs += SAMPLE_PERIOD_US;
    ReadIMU();
    sampleCount++;
    if (sampleCount >= WINDOW_SAMPLES && sampleCount % HOP_SAMPLES == 0) {
      UpdateAlert();
    }
  }
  delay(1);  // Lets the processor sleep and Bluetooth run between samples.
}
