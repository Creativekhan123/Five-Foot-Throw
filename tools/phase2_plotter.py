"""
Five-Foot Throw - Phase 2 Live IMU Plotter
==========================================

Reads the CSV stream produced by the Phase 2 firmware over USB serial and
shows three live graphs:

  1. Acceleration X / Y / Z (g)
  2. Angular rate X / Y / Z (deg/s)
  3. Acceleration magnitude |a| (g)  <- the signal used for free-fall detection

Usage (from the project root, with the .venv activated):
    python tools/phase2_plotter.py                 # auto-detect ESP32 port
    python tools/phase2_plotter.py --port COM42    # specify port
    python tools/phase2_plotter.py --log data.csv  # also save raw data to file

Close the PlatformIO Serial Monitor first - only one program can open the
COM port at a time.

Keyboard shortcuts in the plot window:
    c  -> ask the ESP32 to re-run its still calibration
    q  -> quit
"""

import argparse
import collections
import sys
import threading
import time

try:
    import matplotlib.pyplot as plt
    import serial
    import serial.tools.list_ports
    from matplotlib.animation import FuncAnimation
except ModuleNotFoundError as _exc:
    print(f"[ERROR] {_exc}. You are running: {sys.executable}")
    print("Run the plotter with the project environment instead:")
    print(r"    .venv\Scripts\python.exe tools\phase2_plotter.py")
    sys.exit(1)

BAUD_RATE = 115200
WINDOW_SECONDS = 10          # how many seconds of history to show
OUTPUT_RATE_HZ = 50          # must match firmware output rate
MAX_POINTS = WINDOW_SECONDS * OUTPUT_RATE_HZ

# Known USB-to-UART bridge chips used on ESP32 DevKit boards
ESP32_USB_VIDS = {0x1A86, 0x10C4, 0x0403, 0x303A}  # WCH (CH340/CH9102), Silabs CP210x, FTDI, Espressif

FREE_FALL_HINT_G = 0.3       # visual guide line only; real threshold is tuned in Phase 3


def find_esp32_port():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if p.vid in ESP32_USB_VIDS:
            return p.device
    return None


class SerialReader(threading.Thread):
    """Background thread: reads lines from serial and stores parsed samples."""

    def __init__(self, port, log_path=None):
        super().__init__(daemon=True)
        self.ser = serial.Serial(port, BAUD_RATE, timeout=1)
        self.lock = threading.Lock()
        self.data = {k: collections.deque(maxlen=MAX_POINTS)
                     for k in ("t", "ax", "ay", "az", "gx", "gy", "gz", "amag")}
        self.latest_temp = None
        self.lines_ok = 0
        self.lines_bad = 0
        self.running = True
        self.log_file = open(log_path, "w", encoding="utf-8") if log_path else None
        if self.log_file:
            self.log_file.write("t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,amag_g,temp_c\n")

    def send(self, text):
        self.ser.write(text.encode("ascii"))

    def run(self):
        while self.running:
            try:
                raw = self.ser.readline()
            except serial.SerialException as exc:
                print(f"\n[ERROR] Serial connection lost: {exc}")
                self.running = False
                break

            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue

            # Status / info lines from firmware
            if line.startswith("#"):
                print(line)
                continue

            parts = line.split(",")
            if len(parts) != 9:
                self.lines_bad += 1
                continue
            try:
                values = [float(v) for v in parts]
            except ValueError:
                self.lines_bad += 1
                continue

            t_ms, ax, ay, az, gx, gy, gz, amag, temp = values
            with self.lock:
                self.data["t"].append(t_ms / 1000.0)
                self.data["ax"].append(ax)
                self.data["ay"].append(ay)
                self.data["az"].append(az)
                self.data["gx"].append(gx)
                self.data["gy"].append(gy)
                self.data["gz"].append(gz)
                self.data["amag"].append(amag)
                self.latest_temp = temp
            self.lines_ok += 1

            if self.log_file:
                self.log_file.write(line + "\n")

    def snapshot(self):
        with self.lock:
            return {k: list(v) for k, v in self.data.items()}, self.latest_temp

    def close(self):
        self.running = False
        time.sleep(0.1)
        try:
            self.ser.close()
        except Exception:
            pass
        if self.log_file:
            self.log_file.close()


def main():
    parser = argparse.ArgumentParser(description="Five-Foot Throw Phase 2 live IMU plotter")
    parser.add_argument("--port", help="Serial port, e.g. COM42 (auto-detected if omitted)")
    parser.add_argument("--log", help="Optional CSV file to save the raw stream")
    args = parser.parse_args()

    port = args.port or find_esp32_port()
    if not port:
        print("[ERROR] ESP32 not found. Plug it in or pass --port COMxx.")
        print("Available ports:")
        for p in serial.tools.list_ports.comports():
            print(f"  {p.device}: {p.description}")
        sys.exit(1)

    print(f"Connecting to {port} @ {BAUD_RATE} baud ...")
    try:
        reader = SerialReader(port, args.log)
    except serial.SerialException as exc:
        print(f"[ERROR] Cannot open {port}: {exc}")
        print("Is the PlatformIO Serial Monitor still open? Close it and retry.")
        sys.exit(1)
    reader.start()

    # ---------- Figure layout ----------
    fig, (ax_acc, ax_gyro, ax_mag) = plt.subplots(3, 1, figsize=(11, 8), sharex=True)
    fig.canvas.manager.set_window_title("Five-Foot Throw - Phase 2 IMU Live Data")

    l_ax, = ax_acc.plot([], [], label="aX", color="tab:red")
    l_ay, = ax_acc.plot([], [], label="aY", color="tab:green")
    l_az, = ax_acc.plot([], [], label="aZ", color="tab:blue")
    ax_acc.set_ylabel("Acceleration (g)")
    ax_acc.legend(loc="upper left", ncol=3)
    ax_acc.grid(True, alpha=0.3)

    l_gx, = ax_gyro.plot([], [], label="gX", color="tab:red")
    l_gy, = ax_gyro.plot([], [], label="gY", color="tab:green")
    l_gz, = ax_gyro.plot([], [], label="gZ", color="tab:blue")
    ax_gyro.set_ylabel("Angular rate (deg/s)")
    ax_gyro.legend(loc="upper left", ncol=3)
    ax_gyro.grid(True, alpha=0.3)

    l_mag, = ax_mag.plot([], [], label="|a|", color="black")
    ax_mag.axhline(1.0, color="tab:green", linestyle="--", linewidth=1, label="1 g (at rest)")
    ax_mag.axhline(FREE_FALL_HINT_G, color="tab:orange", linestyle="--", linewidth=1,
                   label=f"{FREE_FALL_HINT_G} g (free-fall zone below)")
    ax_mag.set_ylabel("|a| (g)")
    ax_mag.set_xlabel("Time (s)")
    ax_mag.legend(loc="upper left", ncol=3)
    ax_mag.grid(True, alpha=0.3)

    status_text = fig.text(0.01, 0.005, "", fontsize=9, family="monospace")

    def autoscale(axis, series, min_span):
        values = [v for s in series for v in s]
        if not values:
            return
        lo, hi = min(values), max(values)
        mid = (lo + hi) / 2
        span = max(hi - lo, min_span) * 1.2
        axis.set_ylim(mid - span / 2, mid + span / 2)

    def update(_frame):
        d, temp = reader.snapshot()
        t = d["t"]
        if not t:
            status_text.set_text("Waiting for data... (calibration takes ~3 s after reset)")
            return

        l_ax.set_data(t, d["ax"]); l_ay.set_data(t, d["ay"]); l_az.set_data(t, d["az"])
        l_gx.set_data(t, d["gx"]); l_gy.set_data(t, d["gy"]); l_gz.set_data(t, d["gz"])
        l_mag.set_data(t, d["amag"])

        t_end = t[-1]
        ax_mag.set_xlim(max(0.0, t_end - WINDOW_SECONDS), max(WINDOW_SECONDS, t_end))
        autoscale(ax_acc, [d["ax"], d["ay"], d["az"]], min_span=2.5)
        autoscale(ax_gyro, [d["gx"], d["gy"], d["gz"]], min_span=20)
        autoscale(ax_mag, [d["amag"], [0.0, 1.2]], min_span=1.2)

        temp_str = f"{temp:.1f} C" if temp is not None else "--"
        status_text.set_text(
            f"Port {port} | aX={d['ax'][-1]:+.3f} aY={d['ay'][-1]:+.3f} aZ={d['az'][-1]:+.3f} g"
            f" | |a|={d['amag'][-1]:.3f} g | temp {temp_str}"
            f" | lines ok {reader.lines_ok}, bad {reader.lines_bad}"
            f"   [c] recalibrate  [q] quit"
        )

    def on_key(event):
        if event.key == "c":
            print("Requesting recalibration - keep the board still...")
            reader.send("c")
        elif event.key == "q":
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)
    _anim = FuncAnimation(fig, update, interval=50, cache_frame_data=False)

    plt.tight_layout(rect=(0, 0.03, 1, 1))
    try:
        plt.show()
    finally:
        reader.close()
        print("Plotter closed.")


if __name__ == "__main__":
    main()
