// Wrapper so PlatformIO (pioarduino) compiles the exact same sketch
// that Arduino IDE opens in firmware/xiao_esp32c3_mpu6050/.
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include "../../firmware/xiao_esp32c3_mpu6050/xiao_esp32c3_mpu6050.ino"
