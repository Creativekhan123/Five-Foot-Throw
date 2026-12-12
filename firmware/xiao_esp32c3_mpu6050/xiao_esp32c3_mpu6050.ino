/*
 * Smart Height Tracker - ESP32 Wireless Maximum Height Measurement System
 * Firmware for Seeed Studio XIAO ESP32C3 + InvenSense MPU6050 (6-axis IMU)
 *
 * Compatible with both Arduino IDE ("XIAO_ESP32C3") and PlatformIO / pioarduino
 * ("seeed_xiao_esp32c3"). Uses only built-in ESP32 libraries (WiFi.h, Wire.h).
 *
 * Wiring (Seeed Studio XIAO ESP32C3 <-> MPU6050 / GY-521 Breakout):
 *   XIAO 3V3      -> MPU6050 VCC
 *   XIAO GND      -> MPU6050 GND
 *   XIAO D4 (IO6) -> MPU6050 SDA
 *   XIAO D5 (IO7) -> MPU6050 SCL
 *   MPU6050 AD0   : GND (or open on GY-521) -> 0x68, 3V3 -> 0x69
 *                   (both addresses auto-detected by firmware)
 *   IMPORTANT: Attach the external IPEX/u.FL Wi-Fi antenna to the XIAO ESP32C3!
 *
 * Architecture (ESP32-C3 is single-core RISC-V):
 *   - High-priority FreeRTOS task (priority 2, Core 0): Deterministic 200 Hz MPU6050
 *     sampling, Mahony quaternion AHRS with adaptive gravity gating, world-frame
 *     vertical acceleration gravity compensation, stationary detection with ZUPT,
 *     microsecond trapezoidal integration, saturation/I2C fault detection, and
 *     monotonic maximum-height tracking.
 *   - Arduino loop() (priority 1, Core 0): Non-blocking Wi-Fi (AP or Station mode)
 *     and TCP command/telemetry server on port 8080 (newline-delimited JSON).
 *     Compatible with the same Python CustomTkinter desktop app (main.py).
 *
 * Protocol (TCP port 8080, newline-terminated):
 *   Commands: START | STOP | RESET | STATUS | PING
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>

// ============================================================================
//  WI-FI CONFIGURATION
// ============================================================================
// Set to 1 for ESP32 Access Point mode (connect laptop to "SmartHeightTracker",
// IP = 192.168.4.1, port = 8080).
// Set to 0 for Station mode (connect XIAO ESP32C3 to laptop/Android hotspot).
#define USE_ACCESS_POINT_MODE 1

static const char* AP_SSID     = "SmartHeightTracker";
static const char* AP_PASSWORD = "height1234"; // Minimum 8 characters

static const char* STA_SSID     = "YOUR_HOTSPOT_NAME";
static const char* STA_PASSWORD = "YOUR_HOTSPOT_PASSWORD";

constexpr uint16_t TCP_PORT = 8080;

// ============================================================================
//  HARDWARE & MPU6050 CONSTANTS (Seeed Studio XIAO ESP32C3)
// ============================================================================
constexpr int      I2C_SDA_PIN  = 6;      // XIAO ESP32C3 D4 = GPIO 6
constexpr int      I2C_SCL_PIN  = 7;      // XIAO ESP32C3 D5 = GPIO 7
constexpr uint32_t I2C_CLOCK_HZ = 200000; // 200 kHz: reliable on breadboard, ~0.75 ms per 14-byte read

constexpr uint8_t  MPU6050_ADDR_PRIMARY   = 0x68; // AD0 = LOW / open (GY-521 default)
constexpr uint8_t  MPU6050_ADDR_SECONDARY = 0x69; // AD0 = HIGH (3.3V)

// MPU6050 Registers (InvenSense Register Map & Descriptions)
constexpr uint8_t REG_SMPLRT_DIV        = 0x19;
constexpr uint8_t REG_CONFIG            = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG       = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG      = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H      = 0x3B; // 14 bytes: ACC(6), TEMP(2), GYR(6), big-endian
constexpr uint8_t REG_SIGNAL_PATH_RESET = 0x68;
constexpr uint8_t REG_PWR_MGMT_1        = 0x6B;
constexpr uint8_t REG_PWR_MGMT_2        = 0x6C;
constexpr uint8_t REG_WHO_AM_I          = 0x75;

// Full-scale sensitivities: Accel +/-16 g (2048 LSB/g), Gyro +/-2000 dps (16.4 LSB/dps)
constexpr float   ACCEL_LSB_PER_G   = 2048.0f;
constexpr float   GYRO_LSB_PER_DPS  = 16.4f;
constexpr int16_t SATURATION_COUNTS = 31800; // ~97% of +/-32767 full scale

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
constexpr float    ZERO_REF_MAX_GYRO     = 15.0f; // deg/s
constexpr float    ZERO_REF_MAX_ACC_STEP = 0.035f; // g sample-to-sample delta

// Mahony AHRS gains (accelerometer correction gated to near-1g only)
constexpr float AHRS_KP            = 1.20f;
constexpr float AHRS_KI            = 0.02f;
constexpr float GRAVITY_GATE_MIN_G = 0.80f;
constexpr float GRAVITY_GATE_MAX_G = 1.20f;

// Vertical linear acceleration filtering & ZUPT stationary detector
constexpr float    AZ_EMA_ALPHA           = 0.45f;
constexpr float    STATIONARY_ACC_TOL_G   = 0.055f;
constexpr float    STATIONARY_GYRO_DPS    = 8.0f;
constexpr uint16_t STATIONARY_CONFIRM_CNT = 12;    // 60 ms continuously still
constexpr float    BIAS_TRACK_ALPHA       = 0.01f; // Slow bias tracking only when stationary

// Safety sanity limits
constexpr float    MAX_VALID_HEIGHT_M    = 25.0f;
constexpr uint16_t MAX_CONSEC_I2C_ERRORS = 10;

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
  MeasureState state       = MeasureState::BOOT_CALIBRATING;
  bool         sensorOk    = false;
  bool         valid       = true;
  bool         stationary  = true;
  float        maxHeightM  = 0.0f;
  float        sampleHz    = 0.0f;
  char         warning[64] = "";
};

portMUX_TYPE   gMux = portMUX_INITIALIZER_UNLOCKED;
SharedSnapshot gSnapshot;
PendingCmd     gPendingCmd = PendingCmd::NONE;

uint8_t    gMpuAddr = 0x00;

WiFiServer gServer(TCP_PORT);
WiFiClient gClient;
String     gRxBuffer;

uint32_t gLastTelemetryMs = 0;
uint32_t gLastWifiCheckMs = 0;
bool     gSendImmediate   = false;

// ============================================================================
//  LOW-LEVEL MPU6050 I2C HELPERS
// ============================================================================
bool mpuWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool mpuReadReg(uint8_t addr, uint8_t reg, uint8_t& val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

bool isValidMpuWhoAmI(uint8_t who) {
  // Genuine MPU6050 = 0x68; common compatible variants/clones = 0x69, 0x70, 0x71, 0x72, 0x98
  return (who == 0x68 || who == 0x69 || who == 0x70 ||
          who == 0x71 || who == 0x72 || who == 0x98);
}

struct RawImu {
  int16_t ax, ay, az;
  int16_t temp;
  int16_t gx, gy, gz;
};

// Burst read 14 bytes starting at 0x3B: ACC(6), TEMP(2), GYR(6) (big-endian)
bool mpuReadBurst(RawImu& out) {
  Wire.beginTransmission(gMpuAddr);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(gMpuAddr, (uint8_t)14) != 14) return false;

  uint8_t buf[14];
  for (int i = 0; i < 14; i++) {
    buf[i] = Wire.read();
  }

  out.ax   = (int16_t)((buf[0]  << 8) | buf[1]);
  out.ay   = (int16_t)((buf[2]  << 8) | buf[3]);
  out.az   = (int16_t)((buf[4]  << 8) | buf[5]);
  out.temp = (int16_t)((buf[6]  << 8) | buf[7]);
  out.gx   = (int16_t)((buf[8]  << 8) | buf[9]);
  out.gy   = (int16_t)((buf[10] << 8) | buf[11]);
  out.gz   = (int16_t)((buf[12] << 8) | buf[13]);
  return true;
}

uint8_t detectMpu6050Address(uint8_t& outWho) {
  const uint8_t candidates[2] = { MPU6050_ADDR_PRIMARY, MPU6050_ADDR_SECONDARY };
  for (int i = 0; i < 2; i++) {
    uint8_t who = 0;
    if (mpuReadReg(candidates[i], REG_WHO_AM_I, who)) {
      Serial.printf("[IMU] Probe 0x%02X -> WHO_AM_I=0x%02X\n", candidates[i], who);
      if (isValidMpuWhoAmI(who)) {
        outWho = who;
        return candidates[i];
      }
    }
  }
  outWho = 0x00;
  return 0x00;
}

void scanI2cDiagnostic() {
  Serial.println("[I2C] Scanning bus (SDA=GPIO6/D4, SCL=GPIO7/D5)...");
  int found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      uint8_t who = 0xFF;
      mpuReadReg(addr, REG_WHO_AM_I, who);
      Serial.printf("[I2C]   Found device at 0x%02X (WHO_AM_I 0x75 = 0x%02X)\n", addr, who);
      found++;
    }
  }
  if (found == 0) {
    Serial.println("[I2C]   No I2C devices found! Check VCC->3V3, GND->GND, SDA->D4(IO6), SCL->D5(IO7).");
  }
}

bool mpuInitHardware() {
  for (int attempt = 1; attempt <= 5; attempt++) {
    uint8_t who = 0;
    uint8_t addr = detectMpu6050Address(who);
    if (addr == 0x00) {
      delay(80);
      continue;
    }

    // 1. Device reset for clean state after soft ESP32 reboots
    if (!mpuWriteReg(addr, REG_PWR_MGMT_1, 0x80)) { delay(60); continue; }
    delay(100);

    // 2. Reset gyro, accel, and temp signal paths (datasheet recommendation)
    mpuWriteReg(addr, REG_SIGNAL_PATH_RESET, 0x07);
    delay(50);

    // 3. Wake up and select X-axis gyro PLL clock (more stable than internal RC oscillator)
    if (!mpuWriteReg(addr, REG_PWR_MGMT_1, 0x01)) { delay(60); continue; }
    delay(50);

    // 4. Ensure all 6 accel & gyro axes are active (not in standby)
    if (!mpuWriteReg(addr, REG_PWR_MGMT_2, 0x00)) { delay(60); continue; }

    // 5. DLPF = 3 (~44 Hz accel, ~42 Hz gyro, 1 kHz internal gyro output rate)
    if (!mpuWriteReg(addr, REG_CONFIG, 0x03)) { delay(60); continue; }

    // 6. Sample rate divider = 4 -> 1000 Hz / (1 + 4) = 200 Hz
    if (!mpuWriteReg(addr, REG_SMPLRT_DIV, 0x04)) { delay(60); continue; }

    // 7. Gyro full scale = +/-2000 deg/s (FS_SEL = 3 -> 0x18)
    if (!mpuWriteReg(addr, REG_GYRO_CONFIG, 0x18)) { delay(60); continue; }

    // 8. Accel full scale = +/-16 g (AFS_SEL = 3 -> 0x18)
    if (!mpuWriteReg(addr, REG_ACCEL_CONFIG, 0x18)) { delay(60); continue; }

    // 9. Readback verification to confirm awake state and ranges
    uint8_t pwr = 0xFF, gyrCfg = 0x00, accCfg = 0x00;
    if (!mpuReadReg(addr, REG_PWR_MGMT_1, pwr) ||
        !mpuReadReg(addr, REG_GYRO_CONFIG, gyrCfg) ||
        !mpuReadReg(addr, REG_ACCEL_CONFIG, accCfg)) {
      delay(60);
      continue;
    }

    if ((pwr & 0x40) != 0 || (gyrCfg & 0x18) != 0x18 || (accCfg & 0x18) != 0x18) {
      Serial.printf("[IMU] Config verify failed (PWR=0x%02X, GYR=0x%02X, ACC=0x%02X). Retrying...\n",
                    pwr, gyrCfg, accCfg);
      delay(60);
      continue;
    }

    delay(40); // Allow DLPF and PLL to settle
    gMpuAddr = addr;
    Serial.printf("[IMU] MPU6050 initialised at 0x%02X (WHO_AM_I=0x%02X, PWR=0x%02X, +/-16g, +/-2000dps, 200Hz)\n",
                  gMpuAddr, who, pwr);
    return true;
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
  float accelScale = 1.0f;

  // Quaternion (body -> world, world +Z is vertically upward)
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

    // Shortest-arc quaternion rotating body unit gravity -> world (0, 0, 1)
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
    zeroSamples   = 0;
    zeroWaitTicks = 0;
    zeroSumAx = zeroSumAy = zeroSumAz = 0.0;
    zeroSumGx = zeroSumGy = zeroSumGz = 0.0;
    zeroPrevMagG  = 1.0f;
    zeroHasPrev   = false;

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

  bool updateZeroReference(float axG, float ayG, float azG,
                           float rawGxRad, float rawGyRad, float rawGzRad,
                           float gyroNormDps) {
    zeroWaitTicks++;
    float aMagG = sqrtf(axG * axG + ayG * ayG + azG * azG);
    float accDeltaG = zeroHasPrev ? fabsf(aMagG - zeroPrevMagG) : 0.0f;
    zeroPrevMagG = aMagG;
    zeroHasPrev  = true;

    bool isStill = (gyroNormDps < ZERO_REF_MAX_GYRO) &&
                   (aMagG > 0.75f && aMagG < 1.25f) &&
                   (accDeltaG < ZERO_REF_MAX_ACC_STEP);

    if (isStill) {
      zeroSumAx += axG; zeroSumAy += ayG; zeroSumAz += azG;
      zeroSumGx += rawGxRad; zeroSumGy += rawGyRad; zeroSumGz += rawGzRad;
      zeroSamples++;
    } else {
      zeroSamples = 0;
      zeroSumAx = zeroSumAy = zeroSumAz = 0.0;
      zeroSumGx = zeroSumGy = zeroSumGz = 0.0;
    }

    if (zeroSamples >= ZERO_REF_SAMPLES) {
      float mx = (float)(zeroSumAx / zeroSamples);
      float my = (float)(zeroSumAy / zeroSamples);
      float mz = (float)(zeroSumAz / zeroSamples);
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

    // 1) Mahony quaternion update with adaptive gravity gating
    float wX = gxRad;
    float wY = gyRad;
    float wZ = gzRad;

    if (aMagG >= GRAVITY_GATE_MIN_G && aMagG <= GRAVITY_GATE_MAX_G) {
      float invA = 1.0f / aMagG;
      float axu = axG * invA;
      float ayu = ayG * invA;
      float azu = azG * invA;

      float vx = 2.0f * (qx * qz - qw * qy);
      float vy = 2.0f * (qy * qz + qw * qx);
      float vz = qw * qw - qx * qx - qy * qy + qz * qz;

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

    // 2) World-frame vertical acceleration & gravity compensation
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
      vzMs      = 0.0f;
      prevAzMs2 = 0.0f;
      azFiltMs2 = 0.0f;
      refGravityMs2 = (1.0f - BIAS_TRACK_ALPHA) * refGravityMs2 +
                      BIAS_TRACK_ALPHA * azWorldTotalMs2;
    } else {
      // 5) Microsecond trapezoidal integration
      float prevVz = vzMs;
      vzMs += 0.5f * (prevAzMs2 + azFiltMs2) * dtSec;
      zM   += 0.5f * (prevVz + vzMs) * dtSec;
      prevAzMs2 = azFiltMs2;

      if (isnan(zM) || isinf(zM) || fabsf(zM) > MAX_VALID_HEIGHT_M) {
        valid = false;
        setWarning("Integration diverged; press Reset and retry");
        vzMs = 0.0f;
        return;
      }

      // 6) Monotonic maximum positive height latch (never decreases on descent)
      if (valid && zM > maxHeightM) {
        maxHeightM = zM;
      }
    }
  }
};

// ============================================================================
//  HIGH-PRIORITY 200 HZ IMU TASK (CORE 0 ON SINGLE-CORE ESP32-C3)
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
  delay(250); // Allow 3.3V power rail and Wi-Fi RF startup to settle
  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(20);

  bool sensorOk = mpuInitHardware();
  if (!sensorOk) {
    Serial.println("[IMU] ERROR: MPU6050 not detected at 0x68 or 0x69! Check SDA(D4/IO6), SCL(D5/IO7), VCC->3V3.");
    scanI2cDiagnostic();
    gLocalState = MeasureState::SENSOR_ERROR;
    gEstimator.valid = false;
    gEstimator.setWarning("MPU6050 not responding on I2C (0x68/0x69)");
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

  TickType_t lastWake     = xTaskGetTickCount();
  uint32_t   prevSampleUs = micros();
  uint32_t   rateWindowUs = prevSampleUs;
  uint16_t   rateSamples  = 0;
  float      measuredHz   = (float)SAMPLE_RATE_HZ;
  uint16_t   consecI2cErr = 0;
  uint32_t   lastReinitMs = 0;

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAMPLE_PERIOD_MS));

    // ---- 1. Consume pending command from Wi-Fi loop ----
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
        gSendImmediate = true;
      }
    } else if (cmd == PendingCmd::RESET) {
      gEstimator.resetResult();
      if (sensorOk) {
        gLocalState = MeasureState::IDLE;
      }
      gSendImmediate = true;
    }

    // ---- 2. Attempt recovery if sensor offline (always recalibrate) ----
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
        gSendImmediate = true;
      }
      publishSnapshot(sensorOk, measuredHz);
      continue;
    }
    consecI2cErr = 0;

    rateSamples++;
    uint32_t elapsedRateUs = nowUs - rateWindowUs;
    if (elapsedRateUs >= 1000000UL) {
      measuredHz   = (float)rateSamples * 1e6f / (float)elapsedRateUs;
      rateSamples  = 0;
      rateWindowUs = nowUs;
    }

    // ---- 4. Check sensor saturation ----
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
  json += "\"sensor\":\"MPU6050\",";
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
  WiFi.disconnect(true, true);
  delay(100);
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 4); // Channel 1, visible, max 4 clients
  WiFi.setTxPower(WIFI_POWER_15dBm); // Strong, stable RF output on XIAO ESP32C3
  delay(300);
  Serial.printf("[WIFI] Access Point start: %s | MAC: %s | TxPower: %d\n",
                apOk ? "OK" : "FAILED",
                WiFi.softAPmacAddress().c_str(),
                (int)WiFi.getTxPower());
  Serial.print  ("[WIFI] SSID     : "); Serial.println(AP_SSID);
  Serial.print  ("[WIFI] Password : "); Serial.println(AP_PASSWORD);
  Serial.print  ("[WIFI] ESP32 IP : "); Serial.println(WiFi.softAPIP());
#else
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  WiFi.begin(STA_SSID, STA_PASSWORD);
  WiFi.setTxPower(WIFI_POWER_15dBm);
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
  delay(600); // Do not block on while(!Serial) so wireless/battery operation boots cleanly

  Serial.println("=========================================================");
  Serial.println(" Smart Height Tracker | XIAO ESP32C3 + MPU6050 Firmware");
  Serial.println("=========================================================");

  // Start Wi-Fi first so its RF power-up surge finishes before I2C init & calibration
  setupWiFi();

  // Start deterministic 200 Hz IMU task on Core 0 (ESP32-C3 is single-core)
  xTaskCreatePinnedToCore(
    imuTask,
    "IMU_200Hz",
    8192,
    nullptr,
    2,
    nullptr,
    0
  );
}

void loop() {
  maintainWiFi();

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
    sendJsonLine(buildTelemetryJson());
    gLastTelemetryMs = millis();
  }

  if (gClient && gClient.connected()) {
    while (gClient.available()) {
      char c = (char)gClient.read();
      if (c == '\n') {
        handleCommand(gRxBuffer);
        gRxBuffer = "";
      } else if (c != '\r' && gRxBuffer.length() < 128) {
        gRxBuffer += c;
      }
    }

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

  delay(5);
}
