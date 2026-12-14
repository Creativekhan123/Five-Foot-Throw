/*
 * Smart Height Tracker - ESP32 Wireless Maximum Height Measurement System
 * Firmware for Seeed Studio XIAO ESP32C3 + Bosch BMI160 (6-axis IMU)
 *
 * Compatible with both Arduino IDE ("XIAO_ESP32C3") and PlatformIO / pioarduino
 * ("seeed_xiao_esp32c3"). Uses only built-in ESP32 libraries (WiFi.h, Wire.h).
 *
 * Wiring (Seeed Studio XIAO ESP32C3 <-> BMI160 Breakout):
 *   XIAO 3V3      -> BMI160 VCC / VIN
 *   XIAO GND      -> BMI160 GND
 *   XIAO D4 (IO6) -> BMI160 SDA
 *   XIAO D5 (IO7) -> BMI160 SCL
 *   XIAO 3V3      -> BMI160 CS / CSB  (selects I2C mode; recommended even if pulled up)
 *   BMI160 SA0/SDO: GND -> 0x68, 3V3 -> 0x69 (both addresses auto-detected by firmware)
 *   IMPORTANT: Attach the external IPEX/u.FL Wi-Fi antenna to the XIAO ESP32C3!
 *
 * Architecture (ESP32-C3 is single-core RISC-V):
 *   - High-priority FreeRTOS task (priority 2, Core 0): Deterministic 200 Hz BMI160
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
//  HARDWARE & BMI160 CONSTANTS (Seeed Studio XIAO ESP32C3)
// ============================================================================
constexpr int      I2C_SDA_PIN  = 6;      // XIAO ESP32C3 D4 = GPIO 6
constexpr int      I2C_SCL_PIN  = 7;      // XIAO ESP32C3 D5 = GPIO 7
constexpr uint32_t I2C_CLOCK_HZ = 100000; // 100 kHz: rock-solid on breadboard, ~1.3 ms per 12-byte read

constexpr uint8_t  BMI160_ADDR_PRIMARY   = 0x69; // SA0/SDO = HIGH (common default)
constexpr uint8_t  BMI160_ADDR_SECONDARY = 0x68; // SA0/SDO = LOW
constexpr uint8_t  BMI160_CHIP_ID_VALUE  = 0xD1;

// BMI160 Registers (Bosch Sensortec Datasheet)
constexpr uint8_t REG_CHIP_ID      = 0x00;
constexpr uint8_t REG_ERR_REG      = 0x02;
constexpr uint8_t REG_PMU_STATUS   = 0x03;
constexpr uint8_t REG_DATA_GYR_X_L = 0x0C; // 12 bytes: GYR(6) then ACC(6), little-endian
constexpr uint8_t REG_ACC_CONF     = 0x40;
constexpr uint8_t REG_ACC_RANGE    = 0x41;
constexpr uint8_t REG_GYR_CONF     = 0x42;
constexpr uint8_t REG_GYR_RANGE    = 0x43;
constexpr uint8_t REG_CMD          = 0x7E;

// BMI160 Commands
constexpr uint8_t CMD_SOFT_RESET   = 0xB6;
constexpr uint8_t CMD_ACC_NORMAL   = 0x11;
constexpr uint8_t CMD_GYR_NORMAL   = 0x15;

// Full-scale sensitivities: Accel +/-16 g (2048 LSB/g), Gyro +/-2000 dps (16.384 LSB/dps)
constexpr float   ACCEL_LSB_PER_G   = 2048.0f;
constexpr float   GYRO_LSB_PER_DPS  = 16.384f;
constexpr int16_t SATURATION_COUNTS = 31800; // ~97% of +/-32767 full scale

constexpr float G_STANDARD_MS2 = 9.80665f;
constexpr float DEG_TO_RAD_F   = 0.01745329252f;
constexpr float RAD_TO_DEG_F   = 57.295779513f;

// ============================================================================
//  SAMPLING, FILTER & INTEGRATION PARAMETERS
// ============================================================================
constexpr uint32_t SAMPLE_RATE_HZ      = 200;
constexpr uint32_t SAMPLE_PERIOD_MS    = 1000 / SAMPLE_RATE_HZ; // 5 ms
static_assert(pdMS_TO_TICKS(SAMPLE_PERIOD_MS) >= 1,
              "FreeRTOS tick rate must be >= 200 Hz for deterministic 5 ms sampling");
constexpr uint32_t TELEMETRY_PERIOD_MS = 50;                    // 20 Hz to GUI
constexpr uint32_t WIFI_RETRY_MS       = 5000;

// Boot calibration (2.0 s still)
constexpr uint16_t BOOT_CAL_SAMPLES   = 400;
constexpr float    BOOT_CAL_MAX_STD_G = 0.035f;

// START zero-reference capture (0.30 s stationary window)
constexpr uint16_t ZERO_REF_SAMPLES      = 60;
constexpr uint16_t ZERO_REF_MAX_WAIT     = 400;   // 2.0 s max wait for stillness
constexpr float    ZERO_REF_MAX_GYRO     = 25.0f; // deg/s (tolerates slight hand hold tremor)
constexpr float    ZERO_REF_MAX_ACC_STEP = 0.050f; // g sample-to-sample delta

// Mahony AHRS gains (accelerometer correction gated to near-1g only)
constexpr float AHRS_KP            = 1.20f;
constexpr float AHRS_KI            = 0.02f;
constexpr float GRAVITY_GATE_MIN_G = 0.80f;
constexpr float GRAVITY_GATE_MAX_G = 1.20f;

// Vertical linear acceleration filtering & ZUPT stationary detector
constexpr float    AZ_EMA_ALPHA           = 0.75f; // Preserves crisp launch impulse @ 200 Hz
constexpr float    STATIONARY_ACC_TOL_G   = 0.065f;
constexpr float    STATIONARY_GYRO_DPS    = 14.0f;
constexpr uint16_t STATIONARY_CONFIRM_CNT = 10;    // 50 ms continuously still
constexpr float    BIAS_TRACK_ALPHA       = 0.01f; // Slow bias tracking only when stationary

// Ballistic free-fall & catch-lock parameters (5-ft ball-throw mode)
constexpr float    FREEFALL_ENTER_G       = 0.55f; // Allows mild off-center spin during free-fall
constexpr float    FREEFALL_EXIT_G        = 0.72f; // Hysteresis exit on soft catch
constexpr float    CATCH_IMPACT_G         = 1.45f; // Immediate catch/floor-bounce lock
constexpr float    FREEFALL_MIN_VZ_MS     = 0.50f; // Require upward velocity before entering flight
constexpr uint16_t FREEFALL_CONFIRM_CNT   = 4;     // 20 ms continuously in free-fall
constexpr uint16_t CATCH_CONFIRM_CNT      = 4;     // 20 ms sustained non-free-fall for soft catch
constexpr uint16_t MIN_FLIGHT_SAMPLES     = 10;    // 50 ms minimum flight before soft-catch exit
constexpr uint16_t MAX_FLIGHT_SAMPLES     = 600;   // 3.0 s ballistic flight safety timeout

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

uint8_t    gBmiAddr = 0x00;

WiFiServer gServer(TCP_PORT);
WiFiClient gClient;
String     gRxBuffer;

uint32_t gLastTelemetryMs = 0;
uint32_t gLastWifiCheckMs = 0;
bool     gSendImmediate   = false;

// ============================================================================
//  LOW-LEVEL BMI160 I2C HELPERS
// ============================================================================
bool bmiWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return (Wire.endTransmission(true) == 0);
}

bool bmiReadReg(uint8_t addr, uint8_t reg, uint8_t& val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)1) != 1) return false;
  val = Wire.read();
  return true;
}

struct RawImu {
  int16_t gx, gy, gz;
  int16_t ax, ay, az;
};

// Burst read 12 bytes starting at 0x0C: GYR_X..Z then ACC_X..Z (little-endian!)
bool bmiReadBurst(RawImu& out) {
  Wire.beginTransmission(gBmiAddr);
  Wire.write(REG_DATA_GYR_X_L);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(gBmiAddr, (uint8_t)12) != 12) return false;

  uint8_t buf[12];
  for (int i = 0; i < 12; i++) {
    buf[i] = Wire.read();
  }

  out.gx = (int16_t)((buf[1]  << 8) | buf[0]);
  out.gy = (int16_t)((buf[3]  << 8) | buf[2]);
  out.gz = (int16_t)((buf[5]  << 8) | buf[4]);
  out.ax = (int16_t)((buf[7]  << 8) | buf[6]);
  out.ay = (int16_t)((buf[9]  << 8) | buf[8]);
  out.az = (int16_t)((buf[11] << 8) | buf[10]);
  return true;
}

uint8_t detectBmi160Address() {
  const uint8_t candidates[2] = { BMI160_ADDR_PRIMARY, BMI160_ADDR_SECONDARY };
  for (int i = 0; i < 2; i++) {
    uint8_t chipId = 0;
    if (bmiReadReg(candidates[i], REG_CHIP_ID, chipId)) {
      Serial.printf("[IMU] Probe 0x%02X -> CHIP_ID=0x%02X\n", candidates[i], chipId);
      if (chipId == BMI160_CHIP_ID_VALUE) {
        return candidates[i];
      }
    }
  }
  return 0x00;
}

void scanI2cDiagnostic() {
  Serial.println("[I2C] Scanning bus (SDA=GPIO6/D4, SCL=GPIO7/D5)...");
  int found = 0;
  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      uint8_t reg00 = 0xFF;
      bmiReadReg(addr, 0x00, reg00);
      Serial.printf("[I2C]   Found device at 0x%02X (reg 0x00 = 0x%02X)\n", addr, reg00);
      found++;
    }
  }
  if (found == 0) {
    Serial.println("[I2C]   No I2C devices found! Check VCC->3V3, GND->GND, SDA->D4(IO6), SCL->D5(IO7), CS->3V3.");
  }
}

bool bmiInitHardware() {
  for (int attempt = 1; attempt <= 5; attempt++) {
    uint8_t addr = detectBmi160Address();
    if (addr == 0x00) {
      delay(80);
      continue;
    }

    // 1. Soft reset BMI160 and wait for clean boot
    if (!bmiWriteReg(addr, REG_CMD, CMD_SOFT_RESET)) { delay(80); continue; }
    delay(200);

    // 2. Re-verify CHIP_ID after reset (0xD1) with >=2ms suspend-mode spacing
    uint8_t chipId = 0;
    if (!bmiReadReg(addr, REG_CHIP_ID, chipId) || chipId != BMI160_CHIP_ID_VALUE) {
      delay(80);
      continue;
    }
    delay(5);

    // 3. Switch Accelerometer to Normal Mode (0x11)
    if (!bmiWriteReg(addr, REG_CMD, CMD_ACC_NORMAL)) { delay(80); continue; }
    delay(100);
    uint8_t pmu = 0, errReg = 0;
    bmiReadReg(addr, REG_PMU_STATUS, pmu);
    delay(5);
    bmiReadReg(addr, REG_ERR_REG, errReg);
    delay(5);
    Serial.printf("[IMU] After ACC_NORMAL(0x11): PMU=0x%02X, ERR=0x%02X\n", pmu, errReg);

    // 4. Configure Accel & Gyro ODR/Range BEFORE waking Gyro
    bmiWriteReg(addr, REG_ACC_CONF, 0x19);  delay(5);
    bmiWriteReg(addr, REG_ACC_RANGE, 0x0C); delay(5);
    bmiWriteReg(addr, REG_GYR_CONF, 0x29);  delay(5); // Normal BWP (0x29), 200 Hz ODR
    bmiWriteReg(addr, REG_GYR_RANGE, 0x00); delay(5);

    // 5. Try Gyro Fast Start-up (0x17) -> Normal (0x15)
    bmiWriteReg(addr, REG_CMD, 0x17);
    delay(100);
    bmiReadReg(addr, REG_PMU_STATUS, pmu);
    delay(5);
    bmiReadReg(addr, REG_ERR_REG, errReg);
    delay(5);
    Serial.printf("[IMU] After GYR_FAST(0x17)  : PMU=0x%02X, ERR=0x%02X\n", pmu, errReg);

    bmiWriteReg(addr, REG_CMD, CMD_GYR_NORMAL);
    delay(150);
    bmiReadReg(addr, REG_PMU_STATUS, pmu);
    delay(5);
    bmiReadReg(addr, REG_ERR_REG, errReg);
    delay(5);
    Serial.printf("[IMU] After GYR_NORMAL(0x15): PMU=0x%02X, ERR=0x%02X\n", pmu, errReg);

    if ((pmu & 0x30) != 0x10) {
      delay(80);
      continue;
    }

    gBmiAddr = addr;
    Serial.printf("[IMU] BMI160 initialised at 0x%02X (CHIP_ID=0x%02X, PMU=0x%02X, ERR=0x%02X)\n",
                  gBmiAddr, chipId, pmu, errReg);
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

  // Ballistic free-fall / catch-lock state (for ball throws)
  bool     inBallisticFlight = false;
  bool     throwLocked       = false;
  uint16_t freeFallCount     = 0;
  uint16_t catchCount        = 0;
  uint16_t flightSamples     = 0;
  float    preFallVzMs       = 0.0f;
  float    preFallZM         = 0.0f;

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
    inBallisticFlight = false;
    throwLocked       = false;
    freeFallCount     = 0;
    catchCount        = 0;
    flightSamples     = 0;
    preFallVzMs       = 0.0f;
    preFallZM         = 0.0f;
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
    inBallisticFlight = false;
    throwLocked       = false;
    freeFallCount     = 0;
    catchCount        = 0;
    flightSamples     = 0;
    preFallVzMs       = 0.0f;
    preFallZM         = 0.0f;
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
    if (throwLocked) {
      return;
    }

    float aMagG = sqrtf(axG * axG + ayG * ayG + azG * azG);

    // 1) Mahony quaternion update with adaptive gravity gating
    float wX = gxRad;
    float wY = gyRad;
    float wZ = gzRad;

    if (!inBallisticFlight && aMagG >= GRAVITY_GATE_MIN_G && aMagG <= GRAVITY_GATE_MAX_G) {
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

    // 2) If already in ballistic free-fall, use exact gravity kinematics (-g)
    //    instead of integrating noisy/spun accelerometer data in mid-air.
    if (inBallisticFlight) {
      stationary = false;
      flightSamples++;

      float prevVz = vzMs;
      vzMs -= G_STANDARD_MS2 * dtSec;
      zM   += 0.5f * (prevVz + vzMs) * dtSec;

      if (isnan(zM) || isinf(zM) || fabsf(zM) > MAX_VALID_HEIGHT_M) {
        valid = false;
        setWarning("Integration diverged; press Reset and retry");
        vzMs = 0.0f;
        throwLocked = true;
        return;
      }

      if (valid && zM > maxHeightM) {
        maxHeightM = zM;
      }

      // Detect catch or ground landing to lock the recorded throw peak
      bool impactExit = (aMagG >= CATCH_IMPACT_G);
      bool softExit   = false;
      if (aMagG >= FREEFALL_EXIT_G) {
        catchCount++;
        if (flightSamples >= MIN_FLIGHT_SAMPLES && catchCount >= CATCH_CONFIRM_CNT) {
          softExit = true;
        }
      } else {
        catchCount = 0;
      }

      if (impactExit || softExit || flightSamples >= MAX_FLIGHT_SAMPLES) {
        throwLocked = true;
        vzMs = 0.0f;
      }
      return;
    }

    // 3) World-frame vertical acceleration & gravity compensation
    float r20 = 2.0f * (qx * qz - qw * qy);
    float r21 = 2.0f * (qy * qz + qw * qx);
    float r22 = qw * qw - qx * qx - qy * qy + qz * qz;

    float azWorldTotalMs2 = (r20 * axG + r21 * ayG + r22 * azG) * G_STANDARD_MS2;
    float azLinearRawMs2  = azWorldTotalMs2 - refGravityMs2;

    // 4) Stationary detection (ZUPT)
    float gyroNormDps = sqrtf(gxRad * gxRad + gyRad * gyRad + gzRad * gzRad) * RAD_TO_DEG_F;
    bool sampleStill  = (fabsf(aMagG - (refGravityMs2 / G_STANDARD_MS2)) < STATIONARY_ACC_TOL_G) &&
                        (gyroNormDps < STATIONARY_GYRO_DPS);

    if (sampleStill) {
      if (stillCount < STATIONARY_CONFIRM_CNT) stillCount++;
    } else {
      stillCount = 0;
    }
    stationary = (stillCount >= STATIONARY_CONFIRM_CNT);

    // 5) Low-pass filter vertical acceleration
    azFiltMs2 = (AZ_EMA_ALPHA * azLinearRawMs2) + ((1.0f - AZ_EMA_ALPHA) * azFiltMs2);

    if (stationary) {
      vzMs      = 0.0f;
      prevAzMs2 = 0.0f;
      azFiltMs2 = 0.0f;
      freeFallCount = 0;
      // Suppress micro-drift before any real motion occurs
      if (maxHeightM < 0.03f && fabsf(zM) < 0.04f) {
        zM         = 0.0f;
        maxHeightM = 0.0f;
      }
      refGravityMs2 = (1.0f - BIAS_TRACK_ALPHA) * refGravityMs2 +
                      BIAS_TRACK_ALPHA * azWorldTotalMs2;
    } else {
      // 6) Check for release into ballistic free-fall
      if (aMagG < FREEFALL_ENTER_G && vzMs > FREEFALL_MIN_VZ_MS) {
        freeFallCount++;
        if (freeFallCount >= FREEFALL_CONFIRM_CNT) {
          // Hand off cleanly from the last pre-release state using exact -g steps
          vzMs = preFallVzMs;
          zM   = preFallZM;
          for (uint16_t k = 0; k < FREEFALL_CONFIRM_CNT; k++) {
            float prevVz = vzMs;
            vzMs -= G_STANDARD_MS2 * dtSec;
            zM   += 0.5f * (prevVz + vzMs) * dtSec;
            if (valid && zM > maxHeightM) {
              maxHeightM = zM;
            }
          }
          inBallisticFlight = true;
          flightSamples     = FREEFALL_CONFIRM_CNT;
          catchCount        = 0;
          return;
        }
      } else {
        freeFallCount = 0;
        preFallVzMs   = vzMs;
        preFallZM     = zM;
      }

      // 7) Microsecond trapezoidal integration (hand-lift / launch phase)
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

      // 8) Monotonic maximum positive height latch (never decreases on descent)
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

void requestImmediateTelemetry() {
  portENTER_CRITICAL(&gMux);
  gSendImmediate = true;
  portEXIT_CRITICAL(&gMux);
}

bool consumeImmediateTelemetry() {
  portENTER_CRITICAL(&gMux);
  bool val = gSendImmediate;
  gSendImmediate = false;
  portEXIT_CRITICAL(&gMux);
  return val;
}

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
      if (!bmiReadBurst(r)) {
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

  bool sensorOk = bmiInitHardware();
  if (!sensorOk) {
    Serial.println("[IMU] ERROR: BMI160 not detected at 0x69 or 0x68! Check SDA(D4/IO6), SCL(D5/IO7), CS->3V3.");
    scanI2cDiagnostic();
    gLocalState = MeasureState::SENSOR_ERROR;
    gEstimator.valid = false;
    gEstimator.setWarning("BMI160 not responding on I2C (0x69/0x68)");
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
      gEstimator.setWarning("BMI160 I2C read failure during boot");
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
        requestImmediateTelemetry();
      }
    } else if (cmd == PendingCmd::STOP) {
      if (gLocalState == MeasureState::MEASURING || gLocalState == MeasureState::INITIALIZING) {
        gLocalState = MeasureState::STOPPED;
        requestImmediateTelemetry();
      }
    } else if (cmd == PendingCmd::RESET) {
      gEstimator.resetResult();
      if (sensorOk) {
        gLocalState = MeasureState::IDLE;
      }
      requestImmediateTelemetry();
    }

    // ---- 2. Attempt recovery if sensor offline (always recalibrate) ----
    if (!sensorOk) {
      if (millis() - lastReinitMs >= 2000) {
        lastReinitMs = millis();
        if (bmiInitHardware()) {
          Serial.println("[IMU] BMI160 reconnected on I2C. Running calibration...");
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
            requestImmediateTelemetry();
          }
        }
      }
      publishSnapshot(false, 0.0f);
      continue;
    }

    // ---- 3. Read BMI160 with exact microsecond timestamp ----
    uint32_t nowUs = micros();
    float dtSec = (float)(nowUs - prevSampleUs) * 1e-6f;
    prevSampleUs = nowUs;
    if (dtSec < 0.0005f || dtSec > 0.05f) {
      dtSec = 1.0f / (float)SAMPLE_RATE_HZ;
    }

    RawImu raw;
    if (!bmiReadBurst(raw)) {
      consecI2cErr++;
      if (consecI2cErr >= MAX_CONSEC_I2C_ERRORS) {
        sensorOk = false;
        gLocalState = MeasureState::SENSOR_ERROR;
        gEstimator.valid = false;
        gEstimator.setWarning("Lost I2C communication with BMI160");
        requestImmediateTelemetry();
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

    // ---- 4. Check sensor saturation (ignore post-release / catch impact spikes) ----
    bool accelSat = (abs(raw.ax) >= SATURATION_COUNTS ||
                     abs(raw.ay) >= SATURATION_COUNTS ||
                     abs(raw.az) >= SATURATION_COUNTS);
    bool gyroSat  = (abs(raw.gx) >= SATURATION_COUNTS ||
                     abs(raw.gy) >= SATURATION_COUNTS ||
                     abs(raw.gz) >= SATURATION_COUNTS);

    if (gLocalState == MeasureState::MEASURING &&
        !gEstimator.inBallisticFlight && !gEstimator.throwLocked) {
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
        requestImmediateTelemetry();
      }
    } else if (gLocalState == MeasureState::MEASURING) {
      gEstimator.updateAhrsAndHeight(axG, ayG, azG, gxRad, gyRad, gzRad, dtSec);
      if (gEstimator.throwLocked) {
        gLocalState = MeasureState::STOPPED;
        requestImmediateTelemetry();
      }
    }

    publishSnapshot(true, measuredHz);
  }
}

// ============================================================================
//  WI-FI & TCP JSON SERVER (ARDUINO LOOP)
// ============================================================================
void sendJsonLine(const char* line) {
  if (gClient && gClient.connected()) {
    gClient.print(line);
    gClient.print('\n');
  }
}

void escapeJsonString(const char* src, char* dst, size_t dstSize) {
  size_t j = 0;
  for (size_t i = 0; src[i] != '\0' && j + 2 < dstSize; i++) {
    char c = src[i];
    if (c == '"' || c == '\\') {
      dst[j++] = '\\';
      dst[j++] = c;
    } else if ((uint8_t)c >= 0x20) {
      dst[j++] = c;
    }
  }
  dst[j] = '\0';
}

void sendTelemetryJson() {
  SharedSnapshot snap;
  portENTER_CRITICAL(&gMux);
  snap = gSnapshot;
  portEXIT_CRITICAL(&gMux);

  char safeWarning[96];
  escapeJsonString(snap.warning, safeWarning, sizeof(safeWarning));

  char buf[280];
  snprintf(
    buf, sizeof(buf),
    "{\"type\":\"telemetry\",\"sensor\":\"BMI160\",\"state\":\"%s\","
    "\"sensor_ok\":%s,\"valid\":%s,\"stationary\":%s,"
    "\"max_height_m\":%.4f,\"sample_hz\":%.1f,\"warning\":\"%s\",\"uptime_ms\":%lu}",
    stateToString(snap.state),
    snap.sensorOk ? "true" : "false",
    snap.valid ? "true" : "false",
    snap.stationary ? "true" : "false",
    snap.maxHeightM,
    snap.sampleHz,
    safeWarning,
    (unsigned long)millis()
  );
  sendJsonLine(buf);
}

void sendAck(const char* cmdName, bool ok, const char* note) {
  char safeCmd[32];
  char safeNote[96];
  escapeJsonString(cmdName, safeCmd, sizeof(safeCmd));
  escapeJsonString(note, safeNote, sizeof(safeNote));

  char buf[192];
  snprintf(
    buf, sizeof(buf),
    "{\"type\":\"ack\",\"cmd\":\"%s\",\"ok\":%s,\"note\":\"%s\"}",
    safeCmd, ok ? "true" : "false", safeNote
  );
  sendJsonLine(buf);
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
      sendAck("START", false, "BMI160 not ready");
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
    sendTelemetryJson();
  } else if (line == "PING") {
    char pong[64];
    snprintf(pong, sizeof(pong), "{\"type\":\"pong\",\"uptime_ms\":%lu}", (unsigned long)millis());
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
  Serial.println(" Smart Height Tracker | XIAO ESP32C3 + BMI160 Firmware");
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
    sendTelemetryJson();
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
    if (consumeImmediateTelemetry() || (now - gLastTelemetryMs >= TELEMETRY_PERIOD_MS)) {
      gLastTelemetryMs = now;
      sendTelemetryJson();
    }
  } else if (gClient) {
    gClient.stop();
    Serial.println("[TCP] Client disconnected (measurement state preserved).");
  }

  delay(5);
}
