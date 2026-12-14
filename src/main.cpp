#include <Arduino.h>
#include <Wire.h>
#include <bluefruit.h>
#include <arduinoFFT.h>

// Green when monitoring, red during an alert, blue when the alert clears
// IMU sensor address and power pin
#define IMU_PWR 15
#define IMU_ADDR 0x6A
#define G_PER_COUNT 0.000244f   // Convert accelerometer readings to g
#define DPS_PER_COUNT 0.0175f   // Convert gyro readings to degrees per second
#define SAMPLE_HZ 64  // Samples per second
#define SAMPLE_PERIOD_US 15625  // 1,000,000 us / 64
#define WINDOW_SAMPLES 128      // 2 s window, checked every 64 samples (1 s)
#define HOP_SAMPLES 64  // Check the window every second
// Starting thresholds for the motion detector
#define SHAKE_RMS_G 0.5f
#define ROTATION_RMS_DPS 50.0f
#define RHYTHM_LOW_HZ 2.0f
#define RHYTHM_HIGH_HZ 8.0f
#define ALERT_SCORE 8

// Bluetooth service and alert message
BLEService alertService = BLEService("53594E50-0001-4B4C-8000-00805F9A34FB");
BLECharacteristic alertChr = BLECharacteristic("53594E50-0002-4B4C-8000-00805F9A34FB");
char alertText[] = "SEIZURE ALERT";

// Store the last 2 seconds of acceleration and rotation
int16_t accelX[WINDOW_SAMPLES];
int16_t accelY[WINDOW_SAMPLES];
int16_t accelZ[WINDOW_SAMPLES];
int16_t gyroX[WINDOW_SAMPLES];
int16_t gyroY[WINDOW_SAMPLES];
int16_t gyroZ[WINDOW_SAMPLES];
uint32_t sampleCount = 0;
uint32_t lastSampleUs;

// Arrays used to calculate the FFT and frequency spectrum
float vReal[WINDOW_SAMPLES];
float vImag[WINDOW_SAMPLES];
float spectrum[WINDOW_SAMPLES / 2];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, WINDOW_SAMPLES, SAMPLE_HZ);

// Track the motion score and current alert state
uint8_t score = 0;
bool alertActive = false;

// Write a setting to the IMU using I2C
void WriteIMU(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(reg);
  Wire1.write(value);
  Wire1.endTransmission();
}

// Set up Bluetooth so the phone can receive alerts
void SetupBLE() {
  Bluefruit.autoConnLed(false);  // Keep Bluetooth from controlling the blue LED
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("SynapSense");
  // Set up the notification characteristic
  alertService.begin();
  alertChr.setProperties(CHR_PROPS_NOTIFY);
  alertChr.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  alertChr.setFixedLen(sizeof(alertText));
  alertChr.begin();
  // Make the wristband visible to nearby phones
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(alertService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}

// Shift old readings and put the newest reading first
void AddSample(int16_t *buffer, int16_t value) {
  for (int x = WINDOW_SAMPLES - 1; x >= 1; x--) {
    buffer[x] = buffer[x - 1];
  }
  buffer[0] = value;
}

// Read acceleration and rotation from the IMU
void ReadIMU() {
  uint8_t data[12];
  Wire1.beginTransmission(IMU_ADDR);
  Wire1.write(0x22);  // OUTX_L_G: 6 gyro bytes, then 6 accelerometer bytes
  Wire1.endTransmission(false);
  Wire1.requestFrom(IMU_ADDR, 12);
  for (int i = 0; i < 12; i++) {
    data[i] = Wire1.read();
  }
  // Combine each pair of bytes into one sensor reading
  AddSample(gyroX, (int16_t)((data[1] << 8) | data[0]));
  AddSample(gyroY, (int16_t)((data[3] << 8) | data[2]));
  AddSample(gyroZ, (int16_t)((data[5] << 8) | data[4]));
  AddSample(accelX, (int16_t)((data[7] << 8) | data[6]));
  AddSample(accelY, (int16_t)((data[9] << 8) | data[8]));
  AddSample(accelZ, (int16_t)((data[11] << 8) | data[10]));
}

// Remove the average reading and measure how much the signal changes
// Use the FFT only for the accelerometer readings
float AddAxis(int16_t *buffer, bool useFFT) {
  float mean = 0;
  float sumSquares = 0;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    mean += buffer[i];
  }
  // Subtract the average to remove the constant offset
  mean = mean / WINDOW_SAMPLES;
  for (int i = 0; i < WINDOW_SAMPLES; i++) {
    vReal[i] = buffer[i] - mean;
    vImag[i] = 0;
    sumSquares += vReal[i] * vReal[i];
  }
  if (useFFT) {
    // Apply the Hamming window and convert readings to frequency data
    FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
    FFT.compute(FFTDirection::Forward);
    FFT.complexToMagnitude();
    // Add the frequency power for this axis and skip bin zero
    for (int k = 1; k < WINDOW_SAMPLES / 2; k++) {
      spectrum[k] += vReal[k] * vReal[k];
    }
  }
  return sumSquares;
}

// Check for strong repeated motion and update the alert score
void UpdateAlert() {
  float accelSquares;
  float gyroSquares;
  float shakeRms;
  float rotationRms;
  float rhythmHz;
  int peakBin = 1;

  // Clear the previous frequency spectrum
  for (int k = 0; k < WINDOW_SAMPLES / 2; k++) {
    spectrum[k] = 0;
  }
  // Measure shaking and rotation across all three axes
  accelSquares = AddAxis(accelX, true) + AddAxis(accelY, true) + AddAxis(accelZ, true);
  gyroSquares = AddAxis(gyroX, false) + AddAxis(gyroY, false) + AddAxis(gyroZ, false);
  // Find the strongest frequency bin
  for (int k = 2; k < WINDOW_SAMPLES / 2; k++) {
    if (spectrum[k] > spectrum[peakBin]) {
      peakBin = k;
    }
  }
  // Convert the motion values and frequency to their proper units
  shakeRms = sqrt(accelSquares / WINDOW_SAMPLES) * G_PER_COUNT;
  rotationRms = sqrt(gyroSquares / WINDOW_SAMPLES) * DPS_PER_COUNT;
  rhythmHz = peakBin * (float)SAMPLE_HZ / WINDOW_SAMPLES;

  // Increase the score when all three motion checks pass
  if (shakeRms >= SHAKE_RMS_G && rotationRms >= ROTATION_RMS_DPS &&
      rhythmHz >= RHYTHM_LOW_HZ && rhythmHz <= RHYTHM_HIGH_HZ) {
    if (score < ALERT_SCORE) {
      score++;
    }
  } else if (score > 0) {
    score--;
  }

  // Turn on the red LED and send one Bluetooth alert when the score reaches 8
  if (!alertActive && score == ALERT_SCORE) {
    alertActive = true;
    digitalWrite(LED_GREEN, HIGH);
    digitalWrite(LED_BLUE, HIGH);
    digitalWrite(LED_RED, LOW);
    if (alertChr.notifyEnabled()) {
      alertChr.notify(alertText, sizeof(alertText));
    }
  // Clear the alert and turn on the blue LED when the score returns to 0
  } else if (alertActive && score == 0) {
    alertActive = false;
    digitalWrite(LED_RED, HIGH);
    digitalWrite(LED_BLUE, LOW);
  }
}

// Set up the LEDs, sensor and Bluetooth
void setup() {
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  // Start with only the green LED on
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_BLUE, HIGH);
  digitalWrite(LED_GREEN, LOW);
  // Use high drive to power the IMU
  pinMode(IMU_PWR, OUTPUT_H0H1);
  digitalWrite(IMU_PWR, HIGH);
  delay(50);
  Wire1.begin();
  // Set the accelerometer and gyro ranges and sampling rates
  WriteIMU(0x10, 0b01001100);  // CTRL1_XL: 104 Hz, +/-8 g
  WriteIMU(0x11, 0b01000100);  // CTRL2_G: 104 Hz, +/-500 dps
  WriteIMU(0x12, 0b01000100);  // CTRL3_C: block data update, auto-increment
  SetupBLE();
  lastSampleUs = micros();
}

// Read samples at regular intervals
void loop() {
  if (micros() - lastSampleUs >= SAMPLE_PERIOD_US) {
    lastSampleUs += SAMPLE_PERIOD_US;
    ReadIMU();
    sampleCount++;
    // Wait until the window is full and check it every second
    if (sampleCount >= WINDOW_SAMPLES && sampleCount % HOP_SAMPLES == 0) {
      UpdateAlert();
    }
  }
  delay(1);  // Let Bluetooth run between sensor readings
}
