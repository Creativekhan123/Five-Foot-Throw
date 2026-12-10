/*
 * Five-Foot Throw - Smart Ball Height Detection System
 * Phase 3: Reliable Free-Fall Detection Algorithm
 *
 * What this sketch does:
 *   1. Samples the MPU6050 at 200 Hz (5 ms period) using +/-16 g accel,
 *      +/-2000 deg/s gyro, and 44 Hz hardware DLPF.
 *   2. Calibrates gyro bias and resting |a| baseline at startup, then
 *      normalises |a| so rest = 1.000 g even before full Phase 8 calibration.
 *   3. Smooths |a| with an Exponential Moving Average (EMA) filter.
 *   4. Runs a 4-state free-fall detector with hysteresis, sample debouncing,
 *      spin-tolerant thresholds, impact-triggered catch detection, and
 *      post-catch cooldown to prevent false triggers:
 *        IDLE -> FREE_FALL -> CAUGHT -> COOLDOWN -> IDLE
 *   5. Lights the onboard ESP32 LED (GPIO 2) while in FREE_FALL for instant
 *      visual feedback during bench drop tests.
 *
 * Serial commands (115200 baud):
 *   v  -> toggle live telemetry stream (20 Hz)
 *   c  -> re-run still calibration
 *   s  -> print current state and threshold settings
 *
 * Board: DOIT ESP32 DEVKIT V1 | Serial: 115200 baud
 * Wiring (unchanged from Phases 1 & 2):
 *   MPU6050 VCC -> ESP32 3V3
 *   MPU6050 GND -> ESP32 GND
 *   MPU6050 SDA -> ESP32 GPIO 21
 *   MPU6050 SCL -> ESP32 GPIO 22
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------- Hardware pins & I2C ----------------
constexpr int      I2C_SDA_PIN  = 21;
constexpr int      I2C_SCL_PIN  = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000;
constexpr uint8_t  MPU_ADDR     = 0x68;
constexpr int      STATUS_LED   = 2;       // Onboard blue LED on DOIT ESP32 DevKit V1

// ---------------- Sampling & filtering ----------------
constexpr uint32_t SAMPLE_RATE_HZ   = 200;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000UL / SAMPLE_RATE_HZ; // 5000 us
constexpr float    EMA_ALPHA        = 0.25f; // Smoothing factor on |a| (0.0-1.0)

// ---------------- Free-fall detection thresholds ----------------
// Normalised g units (rest = 1.00 g)
constexpr float    FREEFALL_ENTER_G      = 0.35f; // Enter free fall below this (allows slight spin)
constexpr float    FREEFALL_EXIT_G       = 0.65f; // Exit free fall above this (hysteresis band)
constexpr float    CATCH_IMPACT_G        = 1.80f; // Immediate exit on sharp catch/landing impact
constexpr float    LAUNCH_THRUST_G       = 1.50f; // Optional pre-release upward thrust marker
constexpr float    REST_MIN_G            = 0.80f; // Cooldown settle band lower limit
constexpr float    REST_MAX_G            = 1.20f; // Cooldown settle band upper limit

// Debounce / timing guards
constexpr uint8_t  ENTER_CONFIRM_SAMPLES = 6;     // 6 samples @ 200 Hz = 30 ms continuously < 0.35 g
constexpr uint8_t  EXIT_CONFIRM_SAMPLES  = 3;     // 3 samples @ 200 Hz = 15 ms continuously > 0.65 g
constexpr uint32_t LAUNCH_WINDOW_MS      = 600;   // Look-back window for pre-release thrust
constexpr uint32_t MAX_FREEFALL_MS       = 4000;  // Safety timeout (a 5 ft throw is ~1.11 s)
constexpr uint32_t SETTLE_HOLD_MS        = 400;   // Must stay near 1 g this long before re-arming
constexpr uint32_t COOLDOWN_TIMEOUT_MS   = 2500;  // Max time in cooldown before forcing IDLE

// ---------------- Calibration ----------------
constexpr uint16_t CAL_SAMPLES      = 400;   // 2 seconds at 200 Hz
constexpr float    CAL_MAX_NOISE_G  = 0.03f;
constexpr uint8_t  CAL_MAX_ATTEMPTS = 5;

constexpr float G_MS2      = 9.80665f;
constexpr float RAD_TO_DPS = 57.2957795f;

Adafruit_MPU6050 mpu;

enum class State {
  IDLE,
  FREE_FALL,
  CAUGHT,
  COOLDOWN
};

const char* stateName(State s) {
  switch (s) {
    case State::IDLE:      return "IDLE";
    case State::FREE_FALL: return "FREE_FALL";
    case State::CAUGHT:    return "CAUGHT";
    case State::COOLDOWN:  return "COOLDOWN";
  }
  return "UNKNOWN";
}

// Calibration values
float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f;
float restMagG  = 1.0f;

// Detector state
State    state             = State::IDLE;
float    filtMagG          = 1.0f;
uint8_t  enterCount        = 0;
uint8_t  exitCount         = 0;
uint32_t lastLaunchMs      = 0;
bool     hadLaunchThrust   = false;
uint32_t freeFallStartMs   = 0;
uint32_t cooldownStartMs   = 0;
uint32_t settleStartMs     = 0;
uint32_t eventNumber       = 0;

// Per-event diagnostics (for evaluating detection quality in Phase 3)
float    evMinMagG         = 10.0f;
float    evPeakCatchG      = 0.0f;
float    evMaxSpinDps      = 0.0f;
const char* evExitReason   = "";

// Loop timing & telemetry
uint32_t nextSampleUs      = 0;
bool     verboseTelemetry  = false;
uint8_t  telemetryDivider  = 0;

struct ImuSample {
  float ax, ay, az;   // g
  float gx, gy, gz;   // deg/s (raw)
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
  return s;
}

float magnitude3(float x, float y, float z) {
  return sqrtf(x * x + y * y + z * z);
}

void printSettings() {
  Serial.println("-----------------------------------------------------");
  Serial.printf("Current State       : %s\n", stateName(state));
  Serial.printf("Resting |a| baseline: %.4f g\n", restMagG);
  Serial.printf("Enter threshold     : < %.2f g for %u samples (%u ms)\n",
                FREEFALL_ENTER_G, ENTER_CONFIRM_SAMPLES,
                ENTER_CONFIRM_SAMPLES * (1000 / SAMPLE_RATE_HZ));
  Serial.printf("Exit threshold      : > %.2f g for %u samples (%u ms) OR impact >= %.2f g\n",
                FREEFALL_EXIT_G, EXIT_CONFIRM_SAMPLES,
                EXIT_CONFIRM_SAMPLES * (1000 / SAMPLE_RATE_HZ), CATCH_IMPACT_G);
  Serial.printf("EMA filter alpha    : %.2f | Cooldown settle: %lu ms\n",
                EMA_ALPHA, (unsigned long)SETTLE_HOLD_MS);
  Serial.printf("Live telemetry ('v'): %s\n", verboseTelemetry ? "ON" : "OFF");
  Serial.println("-----------------------------------------------------");
}

bool calibrate() {
  Serial.println("\n[CAL] Keep the breadboard completely STILL for 2 seconds...");
  digitalWrite(STATUS_LED, LOW);
  delay(400);

  for (uint8_t attempt = 1; attempt <= CAL_MAX_ATTEMPTS; attempt++) {
    double sGx = 0, sGy = 0, sGz = 0;
    double sMag = 0, sMag2 = 0;

    uint32_t t = micros();
    for (uint16_t i = 0; i < CAL_SAMPLES; i++) {
      while ((int32_t)(micros() - t) < 0) { /* wait */ }
      t += SAMPLE_PERIOD_US;

      ImuSample s = readImu();
      float m = magnitude3(s.ax, s.ay, s.az);
      sGx += s.gx; sGy += s.gy; sGz += s.gz;
      sMag += m;   sMag2 += (double)m * m;
    }

    float meanMag = sMag / CAL_SAMPLES;
    float varMag  = (sMag2 / CAL_SAMPLES) - (double)meanMag * meanMag;
    float stdMag  = sqrtf(varMag > 0 ? varMag : 0);

    if (stdMag > CAL_MAX_NOISE_G) {
      Serial.printf("[CAL] Attempt %u: movement detected (noise=%.4f g). Retrying...\n",
                    attempt, stdMag);
      continue;
    }

    gyroBiasX = sGx / CAL_SAMPLES;
    gyroBiasY = sGy / CAL_SAMPLES;
    gyroBiasZ = sGz / CAL_SAMPLES;
    restMagG  = (meanMag > 0.5f) ? meanMag : 1.0f;
    filtMagG  = 1.0f;

    Serial.printf("[CAL] PASS | Rest |a|=%.4f g (noise=%.4f g) | Gyro bias=(%.2f, %.2f, %.2f) dps\n",
                  restMagG, stdMag, gyroBiasX, gyroBiasY, gyroBiasZ);
    return true;
  }

  Serial.println("[CAL] FAILED: board kept moving. Using default rest=1.00 g.");
  restMagG = 1.0f;
  filtMagG = 1.0f;
  return false;
}

void resetDetectorToIdle() {
  state           = State::IDLE;
  enterCount      = 0;
  exitCount       = 0;
  hadLaunchThrust = false;
  digitalWrite(STATUS_LED, LOW);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(STATUS_LED, OUTPUT);
  digitalWrite(STATUS_LED, LOW);

  Serial.println("=====================================================");
  Serial.println(" Five-Foot Throw | Phase 3: Free-Fall Detection");
  Serial.println("=====================================================");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  if (!mpu.begin(MPU_ADDR, &Wire)) {
    Serial.println("[FAIL] MPU6050 not found at 0x68. Check wiring and press EN.");
    while (true) { delay(1000); }
  }
  Wire.setClock(I2C_CLOCK_HZ);

  mpu.setAccelerometerRange(MPU6050_RANGE_16_G);
  mpu.setGyroRange(MPU6050_RANGE_2000_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_44_HZ);
  delay(100);

  calibrate();
  printSettings();
  Serial.println("Commands: 'v' = toggle live stream, 'c' = recalibrate, 's' = status");
  Serial.println("[STATE] IDLE - Ready for bench tests (tilt, shake, or short cushion drop).\n");

  resetDetectorToIdle();
  nextSampleUs = micros();
}

void loop() {
  // ---- Handle serial commands ----
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'c' || cmd == 'C') {
      calibrate();
      resetDetectorToIdle();
      Serial.println("[STATE] IDLE - Ready.\n");
      nextSampleUs = micros();
    } else if (cmd == 'v' || cmd == 'V') {
      verboseTelemetry = !verboseTelemetry;
      Serial.printf("[INFO] Live telemetry %s\n", verboseTelemetry ? "ON" : "OFF");
    } else if (cmd == 's' || cmd == 'S') {
      printSettings();
    }
  }

  // ---- Fixed 200 Hz sampling ----
  if ((int32_t)(micros() - nextSampleUs) < 0) {
    return;
  }
  nextSampleUs += SAMPLE_PERIOD_US;
  if ((int32_t)(micros() - nextSampleUs) > (int32_t)SAMPLE_PERIOD_US) {
    nextSampleUs = micros() + SAMPLE_PERIOD_US;
  }

  ImuSample s = readImu();
  float rawMagG = magnitude3(s.ax, s.ay, s.az) / restMagG;
  filtMagG = (EMA_ALPHA * rawMagG) + ((1.0f - EMA_ALPHA) * filtMagG);

  float spinDps = magnitude3(s.gx - gyroBiasX, s.gy - gyroBiasY, s.gz - gyroBiasZ);
  uint32_t nowMs = millis();

  // ---- Free-fall state machine ----
  switch (state) {
    case State::IDLE:
      // Record if we see an upward launch push just before release
      if (rawMagG >= LAUNCH_THRUST_G) {
        lastLaunchMs = nowMs;
      }

      if (filtMagG < FREEFALL_ENTER_G) {
        enterCount++;
        if (enterCount >= ENTER_CONFIRM_SAMPLES) {
          // Free-fall confirmed!
          eventNumber++;
          state           = State::FREE_FALL;
          freeFallStartMs = nowMs;
          exitCount       = 0;
          hadLaunchThrust = (lastLaunchMs > 0) && ((nowMs - lastLaunchMs) <= LAUNCH_WINDOW_MS);
          evMinMagG       = rawMagG;
          evPeakCatchG    = 0.0f;
          evMaxSpinDps    = spinDps;
          evExitReason    = "";

          digitalWrite(STATUS_LED, HIGH); // Visual indicator ON
          Serial.printf("\n[EVENT #%lu] >>> FREE FALL DETECTED! (filt|a|=%.2f g, pre-launch=%s)\n",
                        (unsigned long)eventNumber, filtMagG,
                        hadLaunchThrust ? "YES" : "NO (drop)");
        }
      } else {
        enterCount = 0;
      }
      break;

    case State::FREE_FALL:
      if (rawMagG < evMinMagG)    evMinMagG    = rawMagG;
      if (spinDps > evMaxSpinDps) evMaxSpinDps = spinDps;

      // 1) Immediate catch/landing detection on sharp impact spike
      if (rawMagG >= CATCH_IMPACT_G) {
        evPeakCatchG = rawMagG;
        evExitReason = "IMPACT";
        state        = State::CAUGHT;
      }
      // 2) Normal hysteresis exit (soft catch)
      else if (filtMagG > FREEFALL_EXIT_G) {
        exitCount++;
        if (rawMagG > evPeakCatchG) evPeakCatchG = rawMagG;
        if (exitCount >= EXIT_CONFIRM_SAMPLES) {
          evExitReason = "SOFT_CATCH";
          state        = State::CAUGHT;
        }
      }
      // 3) Safety timeout
      else if ((nowMs - freeFallStartMs) >= MAX_FREEFALL_MS) {
        evExitReason = "TIMEOUT";
        state        = State::CAUGHT;
      } else {
        exitCount = 0;
      }
      break;

    case State::CAUGHT:
      digitalWrite(STATUS_LED, LOW); // Visual indicator OFF
      Serial.printf("[EVENT #%lu] <<< FREE FALL ENDED (%s)\n",
                    (unsigned long)eventNumber, evExitReason);
      Serial.printf("            Min |a|=%.3f g | Exit |a|=%.2f g | Max spin=%.1f deg/s\n",
                    evMinMagG, evPeakCatchG, evMaxSpinDps);

      state           = State::COOLDOWN;
      cooldownStartMs = nowMs;
      settleStartMs   = 0;
      break;

    case State::COOLDOWN: {
      bool atRest = (filtMagG >= REST_MIN_G && filtMagG <= REST_MAX_G);
      if (atRest) {
        if (settleStartMs == 0) {
          settleStartMs = nowMs;
        }
        if ((nowMs - settleStartMs) >= SETTLE_HOLD_MS) {
          resetDetectorToIdle();
          Serial.println("[STATE] IDLE - Settled and ready for next test.\n");
        }
      } else {
        settleStartMs = 0;
        if ((nowMs - cooldownStartMs) >= COOLDOWN_TIMEOUT_MS) {
          resetDetectorToIdle();
          Serial.println("[STATE] IDLE - Ready (cooldown timeout).\n");
        }
      }
      break;
    }
  }

  // ---- Optional 20 Hz live telemetry ('v' command) ----
  if (verboseTelemetry) {
    telemetryDivider++;
    if (telemetryDivider >= 10) { // 200 Hz / 10 = 20 Hz
      telemetryDivider = 0;
      Serial.printf("t=%lu ms | raw|a|=%.3f g | filt|a|=%.3f g | spin=%.1f dps | %s\n",
                    (unsigned long)nowMs, rawMagG, filtMagG, spinDps, stateName(state));
    }
  }
}
