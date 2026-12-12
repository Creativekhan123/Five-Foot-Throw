# Smart Height Tracker — ESP32 Wireless Maximum Height Measurement System

A wireless vertical height-tracking system built with a **Seeed Studio XIAO ESP32C3**, an **MPU6050** 6-axis IMU, and a **Python CustomTkinter** desktop application.

When you press **Start**, the ESP32 treats its **current stationary position** as `0.00 ft` (regardless of height above the floor), estimates its 3D orientation to compensate for gravity, integrates world-frame vertical acceleration using microsecond timestamps, and latches the **maximum upward height reached**. Moving downwards never decreases the displayed peak. Pressing **Stop** pauses measurement while keeping the recorded peak.

---

## Project Structure

```text
Five-Foot Throw/
├── main.py                                           # Python desktop app entry point
├── gui.py                                            # CustomTkinter modern GUI
├── esp32_client.py                                   # Background-threaded Wi-Fi TCP client
├── config.py                                         # IP, port, timeout & conversion settings
├── requirements.txt                                  # Python dependencies
├── platformio.ini                                    # pioarduino build/upload config
├── firmware/
│   └── xiao_esp32c3_mpu6050/
│       └── xiao_esp32c3_mpu6050.ino                  # XIAO ESP32C3 + MPU6050 sketch (Arduino IDE & pioarduino)
└── README.md
```

---

## 1. Hardware Wiring (Seeed Studio XIAO ESP32C3 ↔ MPU6050)

| Seeed Studio XIAO ESP32C3 | MPU6050 (GY-521) | Notes |
| :--- | :--- | :--- |
| **3V3** | **VCC** | Safe 3.3 V power & I2C logic level |
| **GND** | **GND** | Common ground |
| **D4 (GPIO 6)** | **SDA** | Hardware I2C data (200 kHz) |
| **D5 (GPIO 7)** | **SCL** | Hardware I2C clock (200 kHz) |
| **GND** (or open on GY-521) | **AD0** | `0x68` when LOW/open, `0x69` when 3V3 (both auto-detected) |

- **Important:** Attach the external IPEX/u.FL Wi-Fi antenna to the XIAO ESP32C3 before powering on.
- Confirmed I2C addresses auto-detected by firmware: `0x68` and `0x69` (`WHO_AM_I = 0x68` or compatible variants).

---

## 2. Flashing the ESP32 Firmware

The firmware uses only built-in ESP32 libraries (`WiFi.h` and `Wire.h`) — no external Arduino libraries are required.

### Option A: pioarduino / PlatformIO (recommended in this workspace)
```powershell
pio run -e xiao_esp32c3_mpu6050 -t upload
pio device monitor -e xiao_esp32c3_mpu6050
```

### Option B: Arduino IDE
1. Open `firmware/xiao_esp32c3_mpu6050/xiao_esp32c3_mpu6050.ino`.
2. Select **Tools → Board → esp32 → XIAO_ESP32C3** and your COM port.
3. Click **Upload** and open Serial Monitor at **115200 baud**.

### Wi-Fi Mode Selection
In `firmware/xiao_esp32c3_mpu6050/xiao_esp32c3_mpu6050.ino`:
- **Default — ESP32 Access Point Mode (`#define USE_ACCESS_POINT_MODE 1`):**
  - No router or internet needed.
  - Connect your laptop Wi-Fi to **`SmartHeightTracker`** (password: **`height1234`**).
  - ESP32 IP address is **`192.168.4.1`** (port `8080`).
- **Optional — Laptop / Android Hotspot Mode (`#define USE_ACCESS_POINT_MODE 0`):**
  - Set `STA_SSID` and `STA_PASSWORD` to your hotspot credentials and re-upload.
  - Check Serial Monitor (115200 baud) for the assigned `ESP32 IP` and enter it in the GUI.

---

## 3. Running the Python Desktop Application

### Using the existing project virtual environment
```powershell
.venv\Scripts\python.exe main.py
```

### Fresh Python installation (if setting up on another PC)
```powershell
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python main.py
```

---

## 4. Operating Procedure (Staged Validation)

### Stage 1 & 2 — Wi-Fi Connection & Commands
1. Power the ESP32 and keep the sensor **still on a flat surface for 2 seconds** during boot calibration.
2. Connect your laptop to the **`SmartHeightTracker`** Wi-Fi network (or your configured hotspot).
3. Launch `main.py`, verify the IP (`192.168.4.1`), and click **Connect**.
4. Confirm:
   - **ESP32 Connection** turns green (`Connected`).
   - **Sensor Communication** turns green (`MPU6050 OK (200 Hz)`).
   - **Measurement Status** shows `Idle`.
5. Test **Start**, **Stop**, and **Reset** buttons and verify status transitions (`Zeroing Ref...` → `Measuring` → `Stopped (Held)` → `Idle`).

### Stage 3, 4 & 5 — Stationary Reference & Peak-Only Tracking
1. Hold the sensor **still at any starting height** (e.g., waist height or desk height).
2. Click **Start** and keep it still for ~0.5 s until status changes to **Measuring**.
3. Lift the sensor straight up smoothly, then lower it back down.
   - Verify the height increases while lifting and **never decreases** when moving downwards.
4. Click **Stop** — verify the maximum height stays locked on screen.
5. Click **Start** from a different height — verify it starts cleanly from `0.00 ft` at the new position.
6. Test disconnect resilience: temporarily disconnect and reconnect Wi-Fi while stopped or measuring — the ESP32 retains the measurement state and max height without silently resetting.

### Stage 6 — Physical Accuracy Verification (30 cm, 50 cm, 100 cm)
Place a ruler or tape measure vertically against a wall and perform **5 smooth vertical lifts** (each lasting ~0.8–1.5 s) from a stationary start for each distance:

| Known Physical Lift | Target (m / ft) | Record Your 5 Readings | Notes |
| :--- | :--- | :--- | :--- |
| **30 cm** | `0.300 m` / `0.98 ft` | | Start & end still |
| **50 cm** | `0.500 m` / `1.64 ft` | | Start & end still |
| **100 cm** | `1.000 m` / `3.28 ft` | | Start & end still |

---

## 5. Honest Physics & Limitations of MPU6050 Inertial Height Estimation

The MPU6050 is an **inertial sensor** (acceleration + angular rate), **not** a direct altitude or distance sensor. Even with Mahony quaternion orientation tracking, gravity compensation, microsecond trapezoidal integration, and Zero-Velocity Updates (ZUPT), double integration of acceleration ($z = \iint a_z\,dt^2$) has fundamental physical limits:

1. **Quadratic Drift ($e_z = \frac{1}{2} b_a t^2$):**
   - A tiny uncompensated vertical acceleration error of just `0.02 g` (~`0.2 m/s²`) produces ~`10 cm` of error in `1.0 s` and ~`40 cm` in `2.0 s`.
   - Tilt/orientation error $\Delta\theta$ leaks horizontal acceleration and gravity into vertical acceleration ($\Delta a_z \approx g(1 - \cos\Delta\theta)$ and $a_{\text{horiz}}\sin\Delta\theta$).
2. **Short Movements Work Best:**
   - Crisp vertical lifts or throws lasting **0.5–1.5 s** starting from a genuinely stationary pose give the cleanest estimates.
   - Slow, drawn-out lifts (> 3 s) or vigorous shaking/tilting will accumulate noticeable drift.
3. **Sensor Saturation & Invalid States:**
   - The firmware monitors for accelerometer saturation (`> 16 g`), gyroscope saturation (`> 2000 deg/s`), I2C dropouts, and movement during `START` zeroing, flagging them explicitly in the GUI instead of hiding bad data.
4. **Recommended Hardware Upgrades (if tighter accuracy is needed after testing):**
   - **Barometric pressure sensor** (e.g., BMP388 / DPS310) fused with IMU via complementary/Kalman filter — removes long-term vertical drift (resolution ~10–20 cm indoors).
   - **Time-of-Flight (ToF) laser rangefinder** (e.g., VL53L1X) when measuring vertical height directly above a flat floor/ceiling (millimetre-to-centimetre accuracy up to 4 m).
   - **Higher-grade IMU** (e.g., ICM-42688-P or BMI270) for lower bias instability and lower noise than MPU6050.
