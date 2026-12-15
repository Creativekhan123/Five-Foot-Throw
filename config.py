"""Configuration constants for Five-Foot Throw — Smart Height Competition Suite."""

from pathlib import Path
import sys

APP_TITLE = "Five-Foot Throw"
APP_SUBTITLE = "Smart Height Competition Arena"

# Default ESP32 Access Point IP (edit in GUI if using laptop/Android hotspot)
DEFAULT_ESP32_IP = "192.168.4.1"
ESP32_TCP_PORT = 8080

# Networking & reliability timings (seconds)
CONNECT_TIMEOUT_S = 3.0
SOCKET_READ_TIMEOUT_S = 0.25
HEARTBEAT_INTERVAL_S = 2.0
LINK_STALE_TIMEOUT_S = 5.0
RECONNECT_DELAY_S = 2.0

# GUI polling interval (milliseconds)
UI_POLL_INTERVAL_MS = 40

# Unit conversions & competition defaults
METERS_TO_FEET = 3.280839895
METERS_TO_CM = 100.0
TARGET_HEIGHT_FT = 5.00
TARGET_TOLERANCE_FT = 0.15

# Minimum height (meters) considered a real throw before auto-prompting to save
MIN_RECORDABLE_HEIGHT_M = 0.10  # ~0.33 ft / 10 cm
# For sensors without firmware catch-lock (e.g., MPU6050), how long the ball
# must rest stationary after peaking before offering to save automatically (sec)
AUTO_SETTLE_PROMPT_DELAY_S = 1.1


def get_app_root() -> Path:
    """Return project directory (or exe directory when frozen with PyInstaller)."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent
    return Path(__file__).resolve().parent


DATA_DIR = get_app_root() / "data"
RECORDS_CSV_PATH = DATA_DIR / "student_throws.csv"
RECORDS_XLSX_PATH = DATA_DIR / "student_throws.xlsx"
SETTINGS_JSON_PATH = DATA_DIR / "competition_settings.json"
