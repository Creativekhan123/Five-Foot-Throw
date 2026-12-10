/*
 * Smart Height Tracker - ESP32 Wireless Maximum Height Measurement System
 * Firmware for ESP32 DevKit V1 + MPU6050 (I2C 0x68, SDA=GPIO 21, SCL=GPIO 22)
 *
 * Compatible with both Arduino IDE and PlatformIO (pioarduino).
 * Uses only built-in ESP32 libraries (WiFi.h, Wire.h) — no extra library installs needed.
 *
 * Architecture:
 *   - Core 1 (high-priority FreeRTOS task): Deterministic 200 Hz MPU6050 sampling,
 *     Mahony quaternion AHRS orientation estimation with adaptive gravity gating,
 *     world-frame vertical acceleration gravity compensation, stationary detection
 *     with Zero-Velocity Updates (ZUPT), microsecond trapezoidal integration,
 *     saturation/I2C fault detection, and monotonic maximum-height tracking.
 *   - Core 0 / Arduino loop(): Non-blocking Wi-Fi (AP or Station mode) and TCP
 *     command/telemetry server on port 8080 (newline-delimited JSON).
 *     Wi-Fi drops or client disconnects NEVER interrupt sampling or silently
 *     reset the active measurement.
 *
 * Protocol (TCP port 8080, newline-terminated):
 *   Commands from Python client:
 *     START  -> Capture current stationary pose as zero-height reference and start measuring
 *     STOP   -> Pause/stop updating measurement and retain maximum recorded height
 *     RESET  -> Clear maximum height and return to IDLE
 *     STATUS -> Request immediate telemetry packet
 *     PING   -> Health check (replies with pong)
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>

// ============================================================================
//  WI-FI CONFIGURATION
// ============================================================================
// Set to 1 for ESP32 Access Point mode (no router/internet needed; connect
// laptop to SSID "SmartHeightTracker" and connect app to 192.168.4.1).
// Set to 0 for Station mode (connect ESP32 to your laptop or Android hotspot).
#define USE_ACCESS_POINT_MODE 1

// Access Point settings (used when USE_ACCESS_POINT_MODE == 1)
static const char* AP_SSID     = "SmartHeightTracker";
static const char* AP_PASSWORD = "height1234"; // Minimum 8 characters

// Station / Hotspot settings (used when USE_ACCESS_POINT_MODE == 0)
static const char* STA_SSID     = "Height Mtr";
static const char* STA_PASSWORD = "11111111";

constexpr uint16_t TCP_PORT = 8080;

// ============================================================================
//  HARDWARE & MPU6050 CONSTANTS
// ============================================================================
constexpr int      I2C_SDA_PIN    = 21;
constexpr int      I2C_SCL_PIN    = 22;
constexpr uint32_t I2C_CLOCK_HZ   = 200000; // 200 kHz: fast enough for 200 Hz, reliable on breadboards
constexpr uint8_t  MPU_ADDR       = 0x68;
constexpr int      STATUS_LED_PIN = 2; // Onboard blue LED (ESP32 DevKit V1)

// MPU6050 registers
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;
constexpr uint8_t REG_CONFIG       = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;
constexpr uint8_t REG_WHO_AM_I     = 0x75;

// Full-scale sensitivities: Accel +/-16 g (2048 LSB/g), Gyro +/-2000 dps (16.4 LSB/dps)
constexpr float   ACCEL_LSB_PER_G    = 2048.0f;
constexpr float   GYRO_LSB_PER_DPS   = 16.4f;
constexpr int16_t SATURATION_COUNTS  = 31800; // ~97% of +/-32767 full scale

constexpr float G_STANDARD_MS2 = 9.80665f;
constexpr float DEG_TO_RAD_F   = 0.01745329252f;
constexpr float RAD_TO_DEG_F   = 57.295779513f;

// ============================================================================
//  SAMPLING, FILTER & INTEGRATION PARAMETERS
// ============================================================================
constexpr uint32_t SAMPLE_RATE_HZ      = 200;
constexpr uint32_t SAMPLE_PERIOD_MS    = 1000 / SAMPLE_RATE_HZ; // 5 ms
constexpr uint32_t TELEMETRY_PERIOD_MS = 50;                    // 20 Hz to GUI
constexpr uint32_t WIFI_RETRY_MS       = 5000;

// Boot calibration (2.0 s still)
constexpr uint16_t BOOT_CAL_SAMPLES   = 400;
constexpr float    BOOT_CAL_MAX_STD_G = 0.035f;

// START zero-reference capture (0.30 s stationary window)
constexpr uint16_t ZERO_REF_SAMPLES      = 60;
constexpr uint16_t ZERO_REF_MAX_WAIT     = 300;   // 1.5 s max wait for stillness
constexpr float    ZERO_REF_MAX_GYRO     = 15.0f; // deg/s max rate while holding still
constexpr float    ZERO_REF_MAX_ACC_STEP = 0.035f; // g max sample-to-sample accel delta

// Mahony AHRS gains (accelerometer correction gated to near-1g only)
constexpr float AHRS_KP            = 1.20f;
constexpr float AHRS_KI            = 0.02f;
constexpr float GRAVITY_GATE_MIN_G = 0.80f;
constexpr float GRAVITY_GATE_MAX_G = 1.20f;

// Vertical linear acceleration filtering & ZUPT stationary detector
constexpr float    AZ_EMA_ALPHA           = 0.45f; // Light noise filter (~2.5 ms lag @ 200 Hz)
constexpr float    STATIONARY_ACC_TOL_G   = 0.055f;
constexpr float    STATIONARY_GYRO_DPS    = 8.0f;
constexpr uint16_t STATIONARY_CONFIRM_CNT = 12;    // 60 ms continuously still
constexpr float    BIAS_TRACK_ALPHA       = 0.01f; // Slow bias tracking only when stationary

// Safety sanity limit for invalid/diverged readings
constexpr float    MAX_VALID_HEIGHT_M     = 25.0f;
constexpr uint16_t MAX_CONSEC_I2C_ERRORS  = 10;

// ============================================================================
//  SHARED TYPES & INTER-TASK COMMUNICATION
// ============================================================================
enum class MeasureState : uint8_t {
  BOOT_CALIBRATING = 0,
  IDLE,
  INITIALIZING,
  MEASURING,
  STOPPED,
  SENSOR_ERROR
};

enum class PendingCmd : uint8_t {
  NONE = 0,
  START,
  STOP,
  RESET
};

const char* stateToString(MeasureState s) {
  switch (s) {
    case MeasureState::BOOT_CALIBRATING: return "CALIBRATING";
    case MeasureState::IDLE:             return "IDLE";
    case MeasureState::INITIALIZING:     return "INITIALIZING";
    case MeasureState::MEASURING:        return "MEASURING";
    case MeasureState::STOPPED:          return "STOPPED";
    case MeasureState::SENSOR_ERROR:     return "ERROR";
  }
  return "UNKNOWN";
}

struct SharedSnapshot {
  MeasureState state         = MeasureState::BOOT_CALIBRATING;
  bool         sensorOk      = false;
  bool         valid         = true;
  bool         stationary    = true;
  float        maxHeightM    = 0.0f;
  float        sampleHz      = 0.0f;
  char         warning[64]   = "";
};

portMUX_TYPE   gMux = portMUX_INITIALIZER_UNLOCKED;
SharedSnapshot gSnapshot;
PendingCmd     gPendingCmd = PendingCmd::NONE;

WiFiServer gServer(TCP_PORT);
WiFiClient gClient;
String     gRxBuffer;

uint32_t gLastTelemetryMs  = 0;
uint32_t gLastWifiCheckMs  = 0;
bool     gSendImmediate    = false;

// ============================================================================
//  LOW-LEVEL MPU6050 I2C HELPERS
// ============================================================================
bool mpuWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool mpuReadReg(uint8_t reg, uint8_t& val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

struct RawImu {
  int16_t ax, ay, az;
  int16_t temp;
  int16_t gx, gy, gz;
};

bool mpuReadBurst(RawImu& out) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  out.ax   = (int16_t)((Wire.read() << 8) | Wire.read());
  out.ay   = (int16_t)((Wire.read() << 8) | Wire.read());
  out.az   = (int16_t)((Wire.read() << 8) | Wire.read());
  out.temp = (int16_t)((Wire.read() << 8) | Wire.read());
  out.gx   = (int16_t)((Wire.read() << 8) | Wire.read());
  out.gy   = (int16_t)((Wire.read() << 8) | Wire.read());
  out.gz   = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

bool mpuInitHardware() {
  for (int attempt = 1; attempt <= 5; attempt++) {
    uint8_t who = 0;
    if (mpuReadReg(REG_WHO_AM_I, who) &&
        (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x98)) {
      // Wake up and use X-gyro PLL clock (more stable than internal RC oscillator)
      if (!mpuWriteReg(REG_PWR_MGMT_1, 0x01)) { delay(40); continue; }
      delay(50);

      // DLPF = 3 (~44 Hz accel, ~42 Hz gyro, 1 kHz internal gyro output rate)
      if (!mpuWriteReg(REG_CONFIG, 0x03)) { delay(40); continue; }
      // Sample rate divider = 4 -> 1000 Hz / (1 + 4) = 200 Hz
      if (!mpuWriteReg(REG_SMPLRT_DIV, 0x04)) { delay(40); continue; }
      // Gyro full scale = +/-2000 deg/s (FS_SEL = 3 -> 0x18)
      if (!mpuWriteReg(REG_GYRO_CONFIG, 0x18)) { delay(40); continue; }
      // Accel full scale = +/-16 g (AFS_SEL = 3 -> 0x18)
      if (!mpuWriteReg(REG_ACCEL_CONFIG, 0x18)) { delay(40); continue; }

      delay(30);
      return true;
    }
    delay(60);
  }
  return false;
}

// ============================================================================
//  ORIENTATION (MAHONY QUATERNION) & VERTICAL INTEGRATION ENGINE
// ============================================================================
class HeightEstimator {
public:
  // Boot calibration parameters
  float gyroBiasX = 0.0f, gyroBiasY = 0.0f, gyroBiasZ = 0.0f; // rad/s
  float accelScale = 1.0f;                                     // normalises rest |a| -> 1.0 g

  // Quaternion (body -> world, where world +Z is vertically upward)
  float qw = 1.0f, qx = 0.0f, qy = 0.0f, qz = 0.0f;
  float intErrX = 0.0f, intErrY = 0.0f, intErrZ = 0.0f;

  // Vertical integration state
  float refGravityMs2 = G_STANDARD_MS2;
  float azFiltMs2     = 0.0f;
  float prevAzMs2     = 0.0f;
  float vzMs          = 0.0f;
  float zM            = 0.0f;
  float maxHeightM    = 0.0f;

  // Stationary / ZUPT state
  uint16_t stillCount = 0;
  bool     stationary = true;

  // START zero-reference accumulation
  uint16_t zeroSamples    = 0;
  uint16_t zeroWaitTicks  = 0;
  double   zeroSumAx      = 0.0, zeroSumAy = 0.0, zeroSumAz = 0.0;
  double   zeroSumGx      = 0.0, zeroSumGy = 0.0, zeroSumGz = 0.0;
  float    zeroPrevMagG   = 1.0f;
  bool     zeroHasPrev    = false;
  bool     zeroWarnedMove = false;

  // Validity & diagnostics
  bool valid = true;
  char warning[64] = "";

  void setWarning(const char* msg) {
    strncpy(warning, msg, sizeof(warning) - 1);
    warning[sizeof(warning) - 1] = '\0';
  }

  void clearWarning() {
    warning[0] = '\0';
  }

  void alignQuaternionToGravity(float gx, float gy, float gz) {
    float norm = sqrtf(gx * gx + gy * gy + gz * gz);
    if (norm < 1e-4f) {
      qw = 1.0f; qx = 0.0f; qy = 0.0f; qz = 0.0f;
      return;
    }
    gx /= norm; gy /= norm; gz /= norm;

    // Shortest-arc quaternion rotating body unit gravity (gx, gy, gz) -> world (0, 0, 1)
    if (gz < -0.9999f) {
      qw = 0.0f; qx = 1.0f; qy = 0.0f; qz = 0.0f;
    } else {
      qw = 1.0f + gz;
      qx = gy;
      qy = -gx;
      qz = 0.0f;
      float qn = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
      qw /= qn; qx /= qn; qy /= qn; qz /= qn;
    }
    intErrX = intErrY = intErrZ = 0.0f;
  }

  void beginZeroReference() {
    zeroSamples    = 0;
    zeroWaitTicks  = 0;
    zeroSumAx      = 0.0;
    zeroSumAy      = 0.0;
    zeroSumAz      = 0.0;
    zeroSumGx      = 0.0;
    zeroSumGy      = 0.0;
    zeroSumGz      = 0.0;
    zeroPrevMagG   = 1.0f;
    zeroHasPrev    = false;
    zeroWarnedMove = false;

    azFiltMs2  = 0.0f;
    prevAzMs2  = 0.0f;
    vzMs       = 0.0f;
    zM         = 0.0f;
    maxHeightM = 0.0f;
    stillCount = STATIONARY_CONFIRM_CNT;
    stationary = true;
    valid      = true;
    clearWarning();
  }

  void resetResult() {
    azFiltMs2  = 0.0f;
    prevAzMs2  = 0.0f;
    vzMs       = 0.0f;
    zM         = 0.0f;
    maxHeightM = 0.0f;
    stillCount = 0;
    stationary = true;
    valid      = true;
    clearWarning();
  }

  // Returns true once zero-height reference is captured
  // Also trims residual gyro bias at the START pose so thermal drift cannot tilt the frame.
  bool updateZeroReference(float axG, float ayG, float azG,
                           float rawGxRad, float rawGyRad, float rawGzRad,
                           float gyroNormDps) {
    zeroWaitTicks++;
    float aMagG = sqrtf(axG * axG + ayG * ayG + azG * azG);
    float accDeltaG = zeroHasPrev ? fabsf(aMagG - zeroPrevMagG) : 0.0f;
    zeroPrevMagG = aMagG;
    zeroHasPrev  = true;

    // Orientation-independent stillness check (handles per-axis accel offsets)
    bool isStill = (gyroNormDps < ZERO_REF_MAX_GYRO) &&
                   (aMagG > 0.75f && aMagG < 1.25f) &&
                   (accDeltaG < ZERO_REF_MAX_ACC_STEP);

    if (isStill) {
      zeroSumAx += axG;
      zeroSumAy += ayG;
      zeroSumAz += azG;
      zeroSumGx += rawGxRad;
      zeroSumGy += rawGyRad;
      zeroSumGz += rawGzRad;
      zeroSamples++;
    } else {
      // Restart clean stillness capture if sensor moved during START
      zeroSamples = 0;
      zeroSumAx = zeroSumAy = zeroSumAz = 0.0;
      zeroSumGx = zeroSumGy = zeroSumGz = 0.0;
      if (zeroWaitTicks > 60) {
        zeroWarnedMove = true;
      }
    }

    if (zeroSamples >= ZERO_REF_SAMPLES) {
      float mx = (float)(zeroSumAx / zeroSamples);
      float my = (float)(zeroSumAy / zeroSamples);
      float mz = (float)(zeroSumAz / zeroSamples);
      // Refine gyro bias right before measuring (eliminates thermal gyro drift)
      gyroBiasX = (float)(zeroSumGx / zeroSamples);
      gyroBiasY = (float)(zeroSumGy / zeroSamples);
      gyroBiasZ = (float)(zeroSumGz / zeroSamples);

      alignQuaternionToGravity(mx, my, mz);
      refGravityMs2 = sqrtf(mx * mx + my * my + mz * mz) * G_STANDARD_MS2;
      azFiltMs2  = 0.0f;
      prevAzMs2  = 0.0f;
      vzMs       = 0.0f;
      zM         = 0.0f;
      maxHeightM = 0.0f;
      stillCount = STATIONARY_CONFIRM_CNT;
      stationary = true;
      clearWarning();
      return true;
    }

    if (zeroWaitTicks >= ZERO_REF_MAX_WAIT) {
      // Timed out waiting for complete stillness — initialise from current reading and warn user
      alignQuaternionToGravity(axG, ayG, azG);
      refGravityMs2 = aMagG * G_STANDARD_MS2;
      valid = false;
      setWarning("Sensor moved during START; hold still and retry");
      return true;
    }

    return false;
  }

  void updateAhrsAndHeight(float axG, float ayG, float azG,
                           float gxRad, float gyRad, float gzRad,
                           float dtSec) {
    float aMagG = sqrtf(axG * axG + ayG * ayG + azG * azG);

    // 1) Mahony quaternion update (adaptive gravity gating)
    // Only trust accelerometer direction when |a| is close to 1 g (not during launch or free fall)
    float wX = gxRad;
    float wY = gyRad;
    float wZ = gzRad;

    if (aMagG >= GRAVITY_GATE_MIN_G && aMagG <= GRAVITY_GATE_MAX_G) {
      float invA = 1.0f / aMagG;
      float axu = axG * invA;
      float ayu = ayG * invA;
      float azu = azG * invA;

      // Estimated world +Z expressed in body frame (3rd row of R)
      float vx = 2.0f * (qx * qz - qw * qy);
      float vy = 2.0f * (qy * qz + qw * qx);
      float vz = qw * qw - qx * qx - qy * qy + qz * qz;

      // Cross product error = measured_gravity x estimated_gravity
      float ex = (ayu * vz - azu * vy);
      float ey = (azu * vx - axu * vz);
      float ez = (axu * vy - ayu * vx);

      if (AHRS_KI > 0.0f) {
        intErrX += AHRS_KI * ex * dtSec;
        intErrY += AHRS_KI * ey * dtSec;
        intErrZ += AHRS_KI * ez * dtSec;
        wX += intErrX;
        wY += intErrY;
        wZ += intErrZ;
      }

      wX += AHRS_KP * ex;
      wY += AHRS_KP * ey;
      wZ += AHRS_KP * ez;
    }

    // Integrate quaternion rate: dq/dt = 0.5 * q (x) (0, wX, wY, wZ)
    float halfDt = 0.5f * dtSec;
    float dqw = (-qx * wX - qy * wY - qz * wZ) * halfDt;
    float dqx = ( qw * wX + qy * wZ - qz * wY) * halfDt;
    float dqy = ( qw * wY - qx * wZ + qz * wX) * halfDt;
    float dqz = ( qw * wZ + qx * wY - qy * wX) * halfDt;

    qw += dqw; qx += dqx; qy += dqy; qz += dqz;
    float qNorm = sqrtf(qw * qw + qx * qx + qy * qy + qz * qz);
    if (qNorm > 1e-6f) {
      float invQ = 1.0f / qNorm;
      qw *= invQ; qx *= invQ; qy *= invQ; qz *= invQ;
    }

    // 2) Rotate body acceleration to world-frame vertical axis (Z) & subtract gravity
    float r20 = 2.0f * (qx * qz - qw * qy);
    float r21 = 2.0f * (qy * qz + qw * qx);
    float r22 = qw * qw - qx * qx - qy * qy + qz * qz;

    float azWorldTotalMs2 = (r20 * axG + r21 * ayG + r22 * azG) * G_STANDARD_MS2;
    float azLinearRawMs2  = azWorldTotalMs2 - refGravityMs2;

    // 3) Stationary detection (ZUPT)
    float gyroNormDps = sqrtf(gxRad * gxRad + gyRad * gyRad + gzRad * gzRad) * RAD_TO_DEG_F;
    bool sampleStill  = (fabsf(aMagG - (refGravityMs2 / G_STANDARD_MS2)) < STATIONARY_ACC_TOL_G) &&
                        (gyroNormDps < STATIONARY_GYRO_DPS);

    if (sampleStill) {
      if (stillCount < STATIONARY_CONFIRM_CNT) stillCount++;
    } else {
      stillCount = 0;
    }
    stationary = (stillCount >= STATIONARY_CONFIRM_CNT);

    // 4) Low-pass filter vertical acceleration
    azFiltMs2 = (AZ_EMA_ALPHA * azLinearRawMs2) + ((1.0f - AZ_EMA_ALPHA) * azFiltMs2);

    if (stationary) {
      // Zero-Velocity Update: eliminates velocity drift while held still
      vzMs      = 0.0f;
      prevAzMs2 = 0.0f;
      azFiltMs2 = 0.0f;
      // Gently track tiny thermal/orientation gravity bias while stationary
      refGravityMs2 = (1.0f - BIAS_TRACK_ALPHA) * refGravityMs2 +
                      BIAS_TRACK_ALPHA * azWorldTotalMs2;
    } else {
      // 5) Microsecond trapezoidal integration for vertical velocity & displacement
      float prevVz = vzMs;
      vzMs += 0.5f * (prevAzMs2 + azFiltMs2) * dtSec;
      zM   += 0.5f * (prevVz + vzMs) * dtSec;
      prevAzMs2 = azFiltMs2;

      // Guard against runaway divergence
      if (isnan(zM) || isinf(zM) || fabsf(zM) > MAX_VALID_HEIGHT_M) {
        valid = false;
        setWarning("Integration diverged; press Reset and retry");
        vzMs = 0.0f;
        return;
      }

      // 6) Monotonic maximum positive vertical displacement latch
      // Never decreases when moving downwards; captures throw apex as vz crosses 0
      if (valid && zM > maxHeightM) {
        maxHeightM = zM;
      }
    }
  }
};

// ============================================================================
//  CORE 1: DETERMINISTIC 200 HZ IMU SAMPLING & ESTIMATION TASK
// ============================================================================
HeightEstimator gEstimator;
MeasureState    gLocalState = MeasureState::BOOT_CALIBRATING;

void publishSnapshot(bool sensorOk, float measuredHz) {
  portENTER_CRITICAL(&gMux);
  gSnapshot.state      = gLocalState;
  gSnapshot.sensorOk   = sensorOk;
  gSnapshot.valid      = gEstimator.valid;
  gSnapshot.stationary = gEstimator.stationary;
  gSnapshot.maxHeightM = gEstimator.maxHeightM;
  gSnapshot.sampleHz   = measuredHz;
  strncpy(gSnapshot.warning, gEstimator.warning, sizeof(gSnapshot.warning) - 1);
  gSnapshot.warning[sizeof(gSnapshot.warning) - 1] = '\0';
  portEXIT_CRITICAL(&gMux);
}

bool runBootCalibration() {
  Serial.println("[CAL] Starting 2-second boot calibration. Keep sensor STILL...");

  for (int attempt = 1; attempt <= 4; attempt++) {
    double sGx = 0, sGy = 0, sGz = 0;
    double sAx = 0, sAy = 0, sAz = 0;
    double sMag = 0, sMag2 = 0;
    bool readFail = false;

    TickType_t lastWake = xTaskGetTickCount();
    for (uint16_t i = 0; i < BOOT_CAL_SAMPLES; i++) {
      vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

      RawImu r;
      if (!mpuReadBurst(r)) {
        readFail = true;
        break;
      }

      float ax = r.ax / ACCEL_LSB_PER_G;
      float ay = r.ay / ACCEL_LSB_PER_G;
      float az = r.az / ACCEL_LSB_PER_G;
      float gx = (r.gx / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
      float gy = (r.gy / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
      float gz = (r.gz / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;

      float m = sqrtf(ax * ax + ay * ay + az * az);
      sAx += ax; sAy += ay; sAz += az;
      sGx += gx; sGy += gy; sGz += gz;
      sMag += m; sMag2 += (double)m * m;
    }

    if (readFail) {
      Serial.println("[CAL] I2C read error during calibration.");
      return false;
    }

    float meanMag = (float)(sMag / BOOT_CAL_SAMPLES);
    float varMag  = (float)((sMag2 / BOOT_CAL_SAMPLES) - (double)meanMag * meanMag);
    float stdMag  = sqrtf(varMag > 0.0f ? varMag : 0.0f);

    if (stdMag > BOOT_CAL_MAX_STD_G) {
      Serial.printf("[CAL] Attempt %d: movement detected (std=%.4f g). Retrying...\n",
                    attempt, stdMag);
      continue;
    }

    gEstimator.gyroBiasX  = (float)(sGx / BOOT_CAL_SAMPLES);
    gEstimator.gyroBiasY  = (float)(sGy / BOOT_CAL_SAMPLES);
    gEstimator.gyroBiasZ  = (float)(sGz / BOOT_CAL_SAMPLES);
    gEstimator.accelScale = (meanMag > 0.5f) ? (1.0f / meanMag) : 1.0f;

    float mx = (float)(sAx / BOOT_CAL_SAMPLES) * gEstimator.accelScale;
    float my = (float)(sAy / BOOT_CAL_SAMPLES) * gEstimator.accelScale;
    float mz = (float)(sAz / BOOT_CAL_SAMPLES) * gEstimator.accelScale;
    gEstimator.alignQuaternionToGravity(mx, my, mz);
    gEstimator.refGravityMs2 = G_STANDARD_MS2;

    Serial.printf("[CAL] OK | rest |a|=%.4f g (scale=%.4f) | gyro bias=(%.2f, %.2f, %.2f) dps\n",
                  meanMag, gEstimator.accelScale,
                  gEstimator.gyroBiasX * RAD_TO_DEG_F,
                  gEstimator.gyroBiasY * RAD_TO_DEG_F,
                  gEstimator.gyroBiasZ * RAD_TO_DEG_F);
    return true;
  }

  Serial.println("[CAL] Warning: board moved during boot calibration; using default scale.");
  gEstimator.accelScale = 1.0f;
  gEstimator.setWarning("Boot calibration moved; restart still for best accuracy");
  return true;
}

void imuTask(void* /*pvParameters*/) {
  delay(200); // Allow 3.3V power rail and Wi-Fi radio startup to settle
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(20);

  bool sensorOk = mpuInitHardware();
  if (!sensorOk) {
    Serial.println("[IMU] ERROR: MPU6050 not detected at 0x68!");
    gLocalState = MeasureState::SENSOR_ERROR;
    gEstimator.valid = false;
    gEstimator.setWarning("MPU6050 not responding on I2C (0x68)");
    publishSnapshot(false, 0.0f);
  } else {
    gLocalState = MeasureState::BOOT_CALIBRATING;
    publishSnapshot(true, 0.0f);

    if (runBootCalibration()) {
      gLocalState = MeasureState::IDLE;
      publishSnapshot(true, (float)SAMPLE_RATE_HZ);
    } else {
      sensorOk = false;
      gLocalState = MeasureState::SENSOR_ERROR;
      gEstimator.valid = false;
      gEstimator.setWarning("MPU6050 I2C read failure during boot");
      publishSnapshot(false, 0.0f);
    }
  }

  TickType_t lastWake       = xTaskGetTickCount();
  uint32_t   prevSampleUs   = micros();
  uint32_t   rateWindowUs   = prevSampleUs;
  uint16_t   rateSamples    = 0;
  float      measuredHz     = (float)SAMPLE_RATE_HZ;
  uint16_t   consecI2cErr   = 0;
  uint32_t   lastReinitMs   = 0;

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

    // ---- 1. Consume pending command from Wi-Fi task ----
    PendingCmd cmd;
    portENTER_CRITICAL(&gMux);
    cmd = gPendingCmd;
    gPendingCmd = PendingCmd::NONE;
    portEXIT_CRITICAL(&gMux);

    if (cmd == PendingCmd::START) {
      if (sensorOk) {
        gEstimator.beginZeroReference();
        gLocalState = MeasureState::INITIALIZING;
        gSendImmediate = true;
      }
    } else if (cmd == PendingCmd::STOP) {
      if (gLocalState == MeasureState::MEASURING || gLocalState == MeasureState::INITIALIZING) {
        gLocalState = MeasureState::STOPPED;
        digitalWrite(STATUS_LED_PIN, LOW);
        gSendImmediate = true;
      }
    } else if (cmd == PendingCmd::RESET) {
      gEstimator.resetResult();
      if (sensorOk) {
        gLocalState = MeasureState::IDLE;
      }
      digitalWrite(STATUS_LED_PIN, LOW);
      gSendImmediate = true;
    }

    // ---- 2. Attempt sensor recovery if currently offline ----
    if (!sensorOk) {
      if (millis() - lastReinitMs >= 2000) {
        lastReinitMs = millis();
        if (mpuInitHardware()) {
          Serial.println("[IMU] MPU6050 reconnected on I2C. Running calibration...");
          gLocalState = MeasureState::BOOT_CALIBRATING;
          gEstimator.clearWarning();
          publishSnapshot(true, 0.0f);
          if (runBootCalibration()) {
            sensorOk = true;
            consecI2cErr = 0;
            gEstimator.valid = true;
            gLocalState = MeasureState::IDLE;
            lastWake = xTaskGetTickCount();
            prevSampleUs = micros();
            gSendImmediate = true;
          }
        }
      }
      publishSnapshot(false, 0.0f);
      continue;
    }

    // ---- 3. Read MPU6050 with exact microsecond timestamp ----
    uint32_t nowUs = micros();
    float dtSec = (float)(nowUs - prevSampleUs) * 1e-6f;
    prevSampleUs = nowUs;
    if (dtSec < 0.0005f || dtSec > 0.05f) {
      dtSec = 1.0f / (float)SAMPLE_RATE_HZ;
    }

    RawImu raw;
    if (!mpuReadBurst(raw)) {
      consecI2cErr++;
      if (consecI2cErr >= MAX_CONSEC_I2C_ERRORS) {
        sensorOk = false;
        gLocalState = MeasureState::SENSOR_ERROR;
        gEstimator.valid = false;
        gEstimator.setWarning("Lost I2C communication with MPU6050");
        digitalWrite(STATUS_LED_PIN, LOW);
        gSendImmediate = true;
      }
      publishSnapshot(sensorOk, measuredHz);
      continue;
    }
    consecI2cErr = 0;

    // Measure actual sampling frequency once per second
    rateSamples++;
    uint32_t elapsedRateUs = nowUs - rateWindowUs;
    if (elapsedRateUs >= 1000000UL) {
      measuredHz   = (float)rateSamples * 1e6f / (float)elapsedRateUs;
      rateSamples  = 0;
      rateWindowUs = nowUs;
    }

    // ---- 4. Check for sensor saturation ----
    bool accelSat = (abs(raw.ax) >= SATURATION_COUNTS ||
                     abs(raw.ay) >= SATURATION_COUNTS ||
                     abs(raw.az) >= SATURATION_COUNTS);
    bool gyroSat  = (abs(raw.gx) >= SATURATION_COUNTS ||
                     abs(raw.gy) >= SATURATION_COUNTS ||
                     abs(raw.gz) >= SATURATION_COUNTS);

    if (gLocalState == MeasureState::MEASURING) {
      if (accelSat) {
        gEstimator.valid = false;
        gEstimator.setWarning("Accelerometer saturated (>16 g); result invalid");
      } else if (gyroSat) {
        gEstimator.valid = false;
        gEstimator.setWarning("Gyroscope saturated (>2000 dps); result invalid");
      }
    }

    // ---- 5. Convert raw counts to calibrated physical units ----
    float axG      = (raw.ax / ACCEL_LSB_PER_G) * gEstimator.accelScale;
    float ayG      = (raw.ay / ACCEL_LSB_PER_G) * gEstimator.accelScale;
    float azG      = (raw.az / ACCEL_LSB_PER_G) * gEstimator.accelScale;
    float rawGxRad = (raw.gx / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
    float rawGyRad = (raw.gy / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
    float rawGzRad = (raw.gz / GYRO_LSB_PER_DPS) * DEG_TO_RAD_F;
    float gxRad    = rawGxRad - gEstimator.gyroBiasX;
    float gyRad    = rawGyRad - gEstimator.gyroBiasY;
    float gzRad    = rawGzRad - gEstimator.gyroBiasZ;

    float gyroNormDps = sqrtf(gxRad * gxRad + gyRad * gyRad + gzRad * gzRad) * RAD_TO_DEG_F;

    // ---- 6. State-specific processing ----
    if (gLocalState == MeasureState::INITIALIZING) {
      if (gEstimator.updateZeroReference(axG, ayG, azG, rawGxRad, rawGyRad, rawGzRad, gyroNormDps)) {
        gLocalState = MeasureState::MEASURING;
        digitalWrite(STATUS_LED_PIN, HIGH);
        gSendImmediate = true;
      }
    } else if (gLocalState == MeasureState::MEASURING) {
      gEstimator.updateAhrsAndHeight(axG, ayG, azG, gxRad, gyRad, gzRad, dtSec);
    }

    publishSnapshot(true, measuredHz);
  }
}

// ============================================================================
//  WI-FI & TCP JSON SERVER (ARDUINO LOOP)
// ============================================================================
void sendJsonLine(const String& line) {
  if (gClient && gClient.connected()) {
    gClient.print(line);
    gClient.print('\n');
  }
}

String buildTelemetryJson() {
  SharedSnapshot snap;
  portENTER_CRITICAL(&gMux);
  snap = gSnapshot;
  portEXIT_CRITICAL(&gMux);

  String json = "{";
  json += "\"type\":\"telemetry\",";
  json += "\"state\":\"";      json += stateToString(snap.state); json += "\",";
  json += "\"sensor_ok\":";    json += snap.sensorOk ? "true" : "false"; json += ",";
  json += "\"valid\":";        json += snap.valid ? "true" : "false"; json += ",";
  json += "\"stationary\":";   json += snap.stationary ? "true" : "false"; json += ",";
  json += "\"max_height_m\":"; json += String(snap.maxHeightM, 4); json += ",";
  json += "\"sample_hz\":";    json += String(snap.sampleHz, 1); json += ",";
  json += "\"warning\":\"";    json += snap.warning; json += "\",";
  json += "\"uptime_ms\":";    json += String(millis());
  json += "}";
  return json;
}

void sendAck(const char* cmdName, bool ok, const char* note) {
  String json = "{";
  json += "\"type\":\"ack\",";
  json += "\"cmd\":\"";  json += cmdName; json += "\",";
  json += "\"ok\":";     json += ok ? "true" : "false"; json += ",";
  json += "\"note\":\""; json += note; json += "\"";
  json += "}";
  sendJsonLine(json);
}

void queueImuCommand(PendingCmd cmd) {
  portENTER_CRITICAL(&gMux);
  gPendingCmd = cmd;
  portEXIT_CRITICAL(&gMux);
}

void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.isEmpty()) return;

  SharedSnapshot snap;
  portENTER_CRITICAL(&gMux);
  snap = gSnapshot;
  portEXIT_CRITICAL(&gMux);

  if (line == "START") {
    if (!snap.sensorOk) {
      sendAck("START", false, "MPU6050 not ready");
    } else if (snap.state == MeasureState::BOOT_CALIBRATING) {
      sendAck("START", false, "Boot calibration in progress");
    } else {
      queueImuCommand(PendingCmd::START);
      sendAck("START", true, "Zeroing reference and starting measurement");
    }
  } else if (line == "STOP") {
    queueImuCommand(PendingCmd::STOP);
    sendAck("STOP", true, "Measurement stopped; max height retained");
  } else if (line == "RESET") {
    queueImuCommand(PendingCmd::RESET);
    sendAck("RESET", true, "Measurement cleared");
  } else if (line == "STATUS") {
    sendJsonLine(buildTelemetryJson());
  } else if (line == "PING") {
    String pong = "{\"type\":\"pong\",\"uptime_ms\":" + String(millis()) + "}";
    sendJsonLine(pong);
  } else {
    sendAck(line.c_str(), false, "Unknown command");
  }
}

void setupWiFi() {
#if USE_ACCESS_POINT_MODE
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  delay(200);
  Serial.println("[WIFI] Access Point mode active.");
  Serial.print  ("[WIFI] SSID     : "); Serial.println(AP_SSID);
  Serial.print  ("[WIFI] Password : "); Serial.println(AP_PASSWORD);
  Serial.print  ("[WIFI] ESP32 IP : "); Serial.println(WiFi.softAPIP());
#else
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(STA_SSID, STA_PASSWORD);
  Serial.printf("[WIFI] Connecting to hotspot '%s'...\n", STA_SSID);

  uint32_t startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs) < 12000) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("[WIFI] Connected! ESP32 IP: ");
    Serial.println(WiFi.localIP());
  } else {
    Serial.println("[WIFI] Not connected yet; will keep retrying in background.");
  }
#endif

  gServer.begin();
  gServer.setNoDelay(true);
  Serial.printf("[TCP]  Listening on port %u\n", TCP_PORT);
}

void maintainWiFi() {
#if !USE_ACCESS_POINT_MODE
  if (WiFi.status() != WL_CONNECTED) {
    uint32_t now = millis();
    if (now - gLastWifiCheckMs >= WIFI_RETRY_MS) {
      gLastWifiCheckMs = now;
      Serial.println("[WIFI] Disconnected; reconnecting (measurement preserved)...");
      WiFi.disconnect();
      WiFi.begin(STA_SSID, STA_PASSWORD);
    }
  }
#endif
}

void setup() {
  Serial.begin(115200);
  delay(600);

  pinMode(STATUS_LED_PIN, OUTPUT);
  digitalWrite(STATUS_LED_PIN, LOW);

  Serial.println("=========================================================");
  Serial.println(" Smart Height Tracker | ESP32 Wireless Max-Height System");
  Serial.println("=========================================================");

  // Start Wi-Fi first so its RF power-up surge finishes before I2C init & calibration
  setupWiFi();

  // Start deterministic 200 Hz IMU task on Core 1 (higher priority than loop)
  xTaskCreatePinnedToCore(
    imuTask,
    "IMU_200Hz",
    8192,
    nullptr,
    2,
    nullptr,
    1
  );
}

void loop() {
  maintainWiFi();

  // Accept incoming Python client (replace stale client if a new one connects)
  WiFiClient incoming = gServer.accept();
  if (incoming) {
    if (gClient && gClient.connected()) {
      gClient.stop();
    }
    gClient = incoming;
    gClient.setNoDelay(true);
    gRxBuffer = "";
    Serial.print("[TCP] Client connected from ");
    Serial.println(gClient.remoteIP());
    // Immediately push current state & retained max height (never resets on reconnect)
    sendJsonLine(buildTelemetryJson());
    gLastTelemetryMs = millis();
  }

  if (gClient && gClient.connected()) {
    // Non-blocking line reader for commands
    while (gClient.available()) {
      char c = (char)gClient.read();
      if (c == '\n') {
        handleCommand(gRxBuffer);
        gRxBuffer = "";
      } else if (c != '\r' && gRxBuffer.length() < 128) {
        gRxBuffer += c;
      }
    }

    // Stream telemetry at 20 Hz (or immediately on state change)
    uint32_t now = millis();
    if (gSendImmediate || (now - gLastTelemetryMs >= TELEMETRY_PERIOD_MS)) {
      gSendImmediate   = false;
      gLastTelemetryMs = now;
      sendJsonLine(buildTelemetryJson());
    }
  } else if (gClient) {
    gClient.stop();
    Serial.println("[TCP] Client disconnected (measurement state preserved).");
  }

  // Keep loop responsive without starving lower-priority tasks
  delay(5);
}
