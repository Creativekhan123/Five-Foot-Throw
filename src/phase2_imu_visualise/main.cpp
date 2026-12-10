/*
 * Five-Foot Throw - Smart Ball Height Detection System
 * Phase 2: Read and visualise MPU6050 accelerometer + gyroscope data
 *
 * What this sketch does:
 *   1. Initialises the MPU6050 using the Adafruit MPU6050 library.
 *   2. Configures sensor ranges suitable for a thrown ball:
 *        - Accelerometer: +/-16 g   (throw and catch impacts can exceed 8 g)
 *        - Gyroscope:     +/-2000 deg/s (a spinning ball rotates fast)
 *        - Digital Low-Pass Filter (DLPF): 44 Hz (removes high-frequency noise)
 *   3. Performs a short "keep still" calibration at start-up:
 *        - Measures gyroscope bias (offset) and subtracts it afterwards.
 *        - Measures the resting acceleration magnitude (should be ~1.00 g)
 *          and its noise level. These numbers are needed for Phase 3.
 *   4. Samples the sensor at 200 Hz with precise micros() timing.
 *   5. Averages every 4 samples (simple moving block average) and streams
 *      the result at 50 Hz as CSV over Serial for plotting.
 *
 * CSV output columns (one line every 20 ms):
 *   t_ms, ax_g, ay_g, az_g, gx_dps, gy_dps, gz_dps, amag_g, temp_c
 *
 * Lines that start with '#' are information/status messages (ignored by the plotter).
 *
 * Serial commands (type in the serial monitor and press Enter):
 *   c  -> re-run the still calibration
 *
 * Board: DOIT ESP32 DEVKIT V1 | Serial: 115200 baud
 * Wiring (unchanged from Phase 1):
 *   MPU6050 VCC -> ESP32 3V3
 *   MPU6050 GND -> ESP32 GND
 *   MPU6050 SDA -> ESP32 GPIO 21
 *   MPU6050 SCL -> ESP32 GPIO 22
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------- Pin and bus configuration ----------------
constexpr int      I2C_SDA_PIN  = 21;
constexpr int      I2C_SCL_PIN  = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000;  // 400 kHz fast mode (needed for high sample rates)
constexpr uint8_t  MPU_ADDR     = 0x68;    // Confirmed in Phase 1

// ---------------- Sampling configuration ----------------
constexpr uint32_t SAMPLE_RATE_HZ     = 200;                       // sensor read rate
constexpr uint32_t SAMPLE_PERIOD_US   = 1000000UL / SAMPLE_RATE_HZ; // 5000 us
constexpr uint8_t  SAMPLES_PER_OUTPUT = 4;                          // 200 Hz / 4 = 50 Hz output

// ---------------- Calibration configuration ----------------
constexpr uint16_t CAL_SAMPLES        = 400;    // 2 seconds at 200 Hz
constexpr float    CAL_MAX_NOISE_G    = 0.03f;  // if |a| std-dev is above this, board was moved
constexpr uint8_t  CAL_MAX_ATTEMPTS   = 5;

constexpr float G_MS2     = 9.80665f;           // standard gravity used by the library
constexpr float RAD_TO_DPS = 57.2957795f;

Adafruit_MPU6050 mpu;

// Gyroscope bias (deg/s), measured during calibration
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;

// Accumulators for the block average
float sumAx = 0, sumAy = 0, sumAz = 0;
float sumGx = 0, sumGy = 0, sumGz = 0;
float sumMag = 0, sumTemp = 0;
uint8_t sampleCount = 0;

uint32_t nextSampleUs = 0;

// One reading converted to convenient units
struct ImuSample {
  float ax, ay, az;   // g
  float gx, gy, gz;   // deg/s (bias NOT removed)
  float tempC;
};

ImuSample readImu() {
  sensors_event_t a, g, t;
  mpu.getEvent(&a, &g, &t);

  ImuSample s;
  s.ax = a.acceleration.x / G_MS2;
  s.ay = a.acceleration.y / G_MS2;
  s.az = a.acceleration.z / G_MS2;
  s.gx = g.gyro.x * RAD_TO_DPS;
  s.gy = g.gyro.y * RAD_TO_DPS;
  s.gz = g.gyro.z * RAD_TO_DPS;
  s.tempC = t.temperature;
  return s;
}

float magnitude(float x, float y, float z) {
  return sqrtf(x * x + y * y + z * z);
}

// Keep the sensor still; measure gyro bias and resting |a| statistics.
bool calibrate() {
  Serial.println("# ---------------------------------------------------");
  Serial.println("# CALIBRATION: keep the breadboard completely STILL...");
  delay(500);

  for (uint8_t attempt = 1; attempt <= CAL_MAX_ATTEMPTS; attempt++) {
    double sGx = 0, sGy = 0, sGz = 0;
    double sMag = 0, sMag2 = 0;

    uint32_t t = micros();
    for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
      while ((int32_t)(micros() - t) < 0) { /* wait for next sample slot */ }
      t += SAMPLE_PERIOD_US;

      ImuSample s = readImu();
      float m = magnitude(s.ax, s.ay, s.az);
      sGx += s.gx; sGy += s.gy; sGz += s.gz;
      sMag += m;   sMag2 += (double)m * m;
    }

    float meanMag = sMag / CAL_SAMPLES;
    float varMag  = (sMag2 / CAL_SAMPLES) - (double)meanMag * meanMag;
    float stdMag  = sqrtf(varMag > 0 ? varMag : 0);

    if (stdMag > CAL_MAX_NOISE_G) {
      Serial.printf("# Attempt %u: movement detected (|a| noise = %.4f g). Retrying...\n",
                    attempt, stdMag);
      continue;
    }

    gyroBiasX = sGx / CAL_SAMPLES;
    gyroBiasY = sGy / CAL_SAMPLES;
    gyroBiasZ = sGz / CAL_SAMPLES;

    Serial.printf("# Gyro bias (deg/s): X=%.3f  Y=%.3f  Z=%.3f\n", gyroBiasX, gyroBiasY, gyroBiasZ);
    Serial.printf("# Resting |a| = %.4f g (ideal 1.000)   noise (std-dev) = %.4f g\n", meanMag, stdMag);
    if (fabsf(meanMag - 1.0f) > 0.08f) {
      Serial.println("# NOTE: resting |a| is more than 8% away from 1 g. Accelerometer");
      Serial.println("#       scale calibration will be added in Phase 8.");
    }
    Serial.println("# CALIBRATION OK");
    Serial.println("# ---------------------------------------------------");
    return true;
  }

  Serial.println("# CALIBRATION FAILED: board kept moving. Gyro bias set to 0.");
  Serial.println("# Place the board on a firm table and send 'c' to retry.");
  gyroBiasX = gyroBiasY = gyroBiasZ = 0.0f;
  return false;
}

void resetAccumulators() {
  sumAx = sumAy = sumAz = 0;
  sumGx = sumGy = sumGz = 0;
  sumMag = sumTemp = 0;
  sampleCount = 0;
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println("# ===================================================");
  Serial.println("# Five-Foot Throw | Phase 2: Read & Visualise IMU Data");
  Serial.println("# ===================================================");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  if (!mpu.begin(MPU_ADDR, &Wire)) {
    Serial.println("# [FAIL] MPU6050 not found at 0x68. Re-check Phase 1 wiring and press EN.");
    while (true) { delay(1000); }
  }
  // Make sure 400 kHz fast mode is still active after library initialisation.
  Wire.setClock(I2C_CLOCK_HZ);

  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  delay(100);  // let the new settings take effect

  Serial.println("# [PASS] MPU6050 initialised: accel +/-16 g, gyro +/-2000 deg/s, DLPF 44 Hz");
  Serial.printf("# Sampling at %lu Hz, output at %lu Hz (average of %u samples)\n",
                (unsigned long)SAMPLE_RATE_HZ,
                (unsigned long)(SAMPLE_RATE_HZ / SAMPLES_PER_OUTPUT),
                SAMPLES_PER_OUTPUT);

  calibrate();

  Serial.println("# t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,amag_g,temp_c");
  resetAccumulators();
  nextSampleUs = micros();
}

void loop() {
  // ---- Handle serial commands ----
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'c' || cmd == 'C') {
      calibrate();
      Serial.println("# t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,amag_g,temp_c");
      resetAccumulators();
      nextSampleUs = micros();
    }
  }

  // ---- Fixed-rate sampling (200 Hz) ----
  if ((int32_t)(micros() - nextSampleUs) < 0) {
    return;  // not time for the next sample yet
  }
  nextSampleUs += SAMPLE_PERIOD_US;
  // If we fell far behind (e.g. serial command handling), resynchronise
  // instead of firing a burst of catch-up samples.
  if ((int32_t)(micros() - nextSampleUs) > (int32_t)SAMPLE_PERIOD_US) {
    nextSampleUs = micros() + SAMPLE_PERIOD_US;
  }

  ImuSample s = readImu();
  float gx = s.gx - gyroBiasX;
  float gy = s.gy - gyroBiasY;
  float gz = s.gz - gyroBiasZ;

  sumAx += s.ax;  sumAy += s.ay;  sumAz += s.az;
  sumGx += gx;    sumGy += gy;    sumGz += gz;
  sumMag += magnitude(s.ax, s.ay, s.az);   // magnitude per sample, then averaged
  sumTemp += s.tempC;
  sampleCount++;

  // ---- Output block average at 50 Hz ----
  if (sampleCount >= SAMPLES_PER_OUTPUT) {
    const float n = sampleCount;
    Serial.printf("%lu,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f,%.1f\n",
                  (unsigned long)millis(),
                  sumAx / n, sumAy / n, sumAz / n,
                  sumGx / n, sumGy / n, sumGz / n,
                  sumMag / n, sumTemp / n);
    resetAccumulators();
  }
}
