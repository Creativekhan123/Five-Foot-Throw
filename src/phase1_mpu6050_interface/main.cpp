/*
 * Five-Foot Throw - Smart Ball Height Detection System
 * Phase 1: Interface MPU6050 with ESP32 DevKit V1
 *
 * Purpose:
 *   1. Initialize the ESP32 I2C bus (SDA = GPIO 21, SCL = GPIO 22).
 *   2. Scan the I2C bus to confirm the MPU6050 is detected.
 *   3. Read the WHO_AM_I register (0x75) to verify chip identity.
 *   4. Wake the MPU6050 from sleep mode (PWR_MGMT_1 register 0x6B).
 *   5. Continuously verify the I2C connection every 2 seconds (catches loose wires).
 *
 * Board: DOIT ESP32 DEVKIT V1
 * Serial Monitor Baud Rate: 115200
 */

#include <Arduino.h>
#include <Wire.h>

// ESP32 DevKit V1 default I2C pins
constexpr int I2C_SDA_PIN = 21;
constexpr int I2C_SCL_PIN = 22;
constexpr uint32_t I2C_CLOCK_HZ = 100000; // 100 kHz standard mode (reliable on breadboards)

// MPU6050 I2C addresses and key registers
constexpr uint8_t MPU6050_ADDR_PRIMARY   = 0x68; // AD0 = LOW (default on GY-521)
constexpr uint8_t MPU6050_ADDR_SECONDARY = 0x69; // AD0 = HIGH
constexpr uint8_t REG_WHO_AM_I           = 0x75;
constexpr uint8_t REG_PWR_MGMT_1         = 0x6B;

uint8_t detectedAddress = 0x00;
bool sensorReady = false;
unsigned long lastCheckMs = 0;
constexpr unsigned long CHECK_INTERVAL_MS = 2000;

bool readRegister(uint8_t devAddr, uint8_t regAddr, uint8_t &value) {
  Wire.beginTransmission(devAddr);
  Wire.write(regAddr);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom(devAddr, (uint8_t)1);
  if (bytesReceived != 1) {
    return false;
  }

  value = Wire.read();
  return true;
}

bool writeRegister(uint8_t devAddr, uint8_t regAddr, uint8_t value) {
  Wire.beginTransmission(devAddr);
  Wire.write(regAddr);
  Wire.write(value);
  return (Wire.endTransmission(true) == 0);
}

void scanI2CBus() {
  Serial.println("\n[Step 1] Scanning I2C bus (addresses 0x08 to 0x77)...");
  int deviceCount = 0;

  for (uint8_t addr = 0x08; addr <= 0x77; addr++) {
    Wire.beginTransmission(addr);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("  -> I2C device found at 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
      deviceCount++;

      if (addr == MPU6050_ADDR_PRIMARY || addr == MPU6050_ADDR_SECONDARY) {
        detectedAddress = addr;
      }
    }
  }

  if (deviceCount == 0) {
    Serial.println("  [FAIL] No I2C devices found. Check VCC, GND, SDA (GPIO 21), and SCL (GPIO 22).");
  } else {
    Serial.print("  Scan complete. Devices found: ");
    Serial.println(deviceCount);
  }
}

bool initMPU6050(uint8_t addr) {
  Serial.println("\n[Step 2] Verifying MPU6050 identity (WHO_AM_I register 0x75)...");

  uint8_t whoAmI = 0x00;
  if (!readRegister(addr, REG_WHO_AM_I, whoAmI)) {
    Serial.println("  [FAIL] Could not read WHO_AM_I register.");
    return false;
  }

  Serial.print("  -> WHO_AM_I value: 0x");
  if (whoAmI < 16) Serial.print("0");
  Serial.println(whoAmI, HEX);

  if (whoAmI == 0x68) {
    Serial.println("  [PASS] Standard MPU6050 confirmed (0x68).");
  } else if (whoAmI == 0x70 || whoAmI == 0x71 || whoAmI == 0x72 || whoAmI == 0x98) {
    Serial.println("  [WARN] Compatible MPU clone/variant detected (WHO_AM_I != 0x68).");
    Serial.println("         I2C communication works; note this ID for Phase 2 library setup.");
  } else {
    Serial.println("  [FAIL] Unexpected WHO_AM_I value. Device may not be an MPU6050.");
    return false;
  }

  Serial.println("\n[Step 3] Waking MPU6050 from sleep mode (PWR_MGMT_1 = 0x00)...");
  if (!writeRegister(addr, REG_PWR_MGMT_1, 0x00)) {
    Serial.println("  [FAIL] Could not write to PWR_MGMT_1 register.");
    return false;
  }
  delay(50); // Allow internal clock and sensor core to stabilize

  uint8_t pwrState = 0xFF;
  if (!readRegister(addr, REG_PWR_MGMT_1, pwrState)) {
    Serial.println("  [FAIL] Could not read back PWR_MGMT_1 register.");
    return false;
  }

  Serial.print("  -> PWR_MGMT_1 readback: 0x");
  if (pwrState < 16) Serial.print("0");
  Serial.println(pwrState, HEX);

  if ((pwrState & 0x40) == 0) { // Bit 6 is SLEEP bit (0 = awake, 1 = sleep)
    Serial.println("  [PASS] MPU6050 is awake and ready!");
    return true;
  } else {
    Serial.println("  [FAIL] MPU6050 is still in sleep mode.");
    return false;
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000); // Give Serial Monitor time to open after reset

  Serial.println("====================================================");
  Serial.println(" Five-Foot Throw | Phase 1: MPU6050 I2C Interface");
  Serial.println("====================================================");
  Serial.print("I2C Pins -> SDA: GPIO ");
  Serial.print(I2C_SDA_PIN);
  Serial.print(", SCL: GPIO ");
  Serial.print(I2C_SCL_PIN);
  Serial.print(" | Clock: ");
  Serial.print(I2C_CLOCK_HZ / 1000);
  Serial.println(" kHz");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);

  scanI2CBus();

  if (detectedAddress != 0x00) {
    sensorReady = initMPU6050(detectedAddress);
  } else {
    Serial.println("\n[FAIL] MPU6050 not detected at 0x68 or 0x69.");
  }

  Serial.println("\n----------------------------------------------------");
  if (sensorReady) {
    Serial.println("PHASE 1 RESULT: PASS - MPU6050 interfaced successfully.");
    Serial.println("Starting connection stability check every 2 seconds...");
  } else {
    Serial.println("PHASE 1 RESULT: FAIL - Fix wiring and press ESP32 EN/RST.");
  }
  Serial.println("----------------------------------------------------");
}

void loop() {
  if (!sensorReady) {
    delay(1000);
    return;
  }

  unsigned long now = millis();
  if (now - lastCheckMs >= CHECK_INTERVAL_MS) {
    lastCheckMs = now;

    uint8_t whoAmI = 0x00;
    if (readRegister(detectedAddress, REG_WHO_AM_I, whoAmI)) {
      Serial.print("[OK] Heartbeat @ ");
      Serial.print(now / 1000);
      Serial.print("s | MPU6050 responding at 0x");
      Serial.print(detectedAddress, HEX);
      Serial.print(" (WHO_AM_I = 0x");
      if (whoAmI < 16) Serial.print("0");
      Serial.print(whoAmI, HEX);
      Serial.println(")");
    } else {
      Serial.print("[ERROR] Heartbeat @ ");
      Serial.print(now / 1000);
      Serial.println("s | Lost I2C communication! Check loose jumper wires.");
    }
  }
}
