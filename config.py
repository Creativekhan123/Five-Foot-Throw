"""Configuration constants for Smart Height Tracker."""

APP_TITLE = "Smart Height Tracker"
APP_SUBTITLE = "ESP32 Wireless Maximum Height Measurement System"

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

# Unit conversions & game target
METERS_TO_FEET = 3.280839895
METERS_TO_CM = 100.0
TARGET_HEIGHT_FT = 5.00
