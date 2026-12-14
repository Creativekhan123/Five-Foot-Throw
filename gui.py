"""Modern CustomTkinter desktop interface for Smart Height Tracker."""

from __future__ import annotations

import queue
import customtkinter as ctk

import config
from esp32_client import ClientEvent, ESP32Client, TelemetryData


# Palette (dark professional instrument theme)
BG_MAIN = "#0F172A"
BG_CARD = "#1E293B"
BG_SUBCARD = "#0B1220"
BORDER_SUBTLE = "#334155"
TEXT_PRIMARY = "#F8FAFC"
TEXT_MUTED = "#94A3B8"

COLOR_OK = "#22C55E"
COLOR_WARN = "#F59E0B"
COLOR_ERR = "#EF4444"
COLOR_INFO = "#38BDF8"
COLOR_NEUTRAL = "#64748B"


class SmartHeightTrackerApp(ctk.CTk):
    """Main desktop GUI window."""

    def __init__(self) -> None:
        super().__init__()

        ctk.set_appearance_mode("dark")
        ctk.set_default_color_theme("blue")

        self.title(config.APP_TITLE)
        self.geometry("760x660")
        self.minsize(680, 600)
        self.configure(fg_color=BG_MAIN)

        self.client = ESP32Client()
        self._conn_state = "DISCONNECTED"
        self._measure_state = "IDLE"
        self._sensor_ok = False
        self._displayed_max_m = 0.0

        self._build_ui()
        self._update_controls()

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(config.UI_POLL_INTERVAL_MS, self._poll_events)

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(2, weight=1)

        # ---- Header ----
        header = ctk.CTkFrame(self, fg_color="transparent")
        header.grid(row=0, column=0, sticky="ew", padx=24, pady=(20, 10))
        header.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            header,
            text=config.APP_TITLE,
            font=ctk.CTkFont(family="Segoe UI", size=26, weight="bold"),
            text_color=TEXT_PRIMARY,
            anchor="w",
        ).grid(row=0, column=0, sticky="w")

        ctk.CTkLabel(
            header,
            text=config.APP_SUBTITLE,
            font=ctk.CTkFont(family="Segoe UI", size=13),
            text_color=TEXT_MUTED,
            anchor="w",
        ).grid(row=1, column=0, sticky="w", pady=(2, 0))

        # ---- Connection & Status Card ----
        conn_card = ctk.CTkFrame(
            self,
            fg_color=BG_CARD,
            corner_radius=14,
            border_width=1,
            border_color=BORDER_SUBTLE,
        )
        conn_card.grid(row=1, column=0, sticky="ew", padx=24, pady=8)
        conn_card.grid_columnconfigure(1, weight=1)

        ctk.CTkLabel(
            conn_card,
            text="ESP32 IP Address",
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            text_color=TEXT_PRIMARY,
        ).grid(row=0, column=0, padx=(18, 10), pady=(16, 12), sticky="w")

        self.ip_entry = ctk.CTkEntry(
            conn_card,
            placeholder_text="192.168.4.1",
            height=36,
            font=ctk.CTkFont(family="Consolas", size=14),
            fg_color=BG_SUBCARD,
            border_color=BORDER_SUBTLE,
        )
        self.ip_entry.insert(0, config.DEFAULT_ESP32_IP)
        self.ip_entry.grid(row=0, column=1, padx=6, pady=(16, 12), sticky="ew")

        self.connect_btn = ctk.CTkButton(
            conn_card,
            text="Connect",
            width=110,
            height=36,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color="#2563EB",
            hover_color="#1D4ED8",
            command=self._on_connect,
        )
        self.connect_btn.grid(row=0, column=2, padx=(8, 6), pady=(16, 12))

        self.disconnect_btn = ctk.CTkButton(
            conn_card,
            text="Disconnect",
            width=110,
            height=36,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color="#334155",
            hover_color="#475569",
            command=self._on_disconnect,
        )
        self.disconnect_btn.grid(row=0, column=3, padx=(4, 18), pady=(16, 12))

        # Status pills strip
        status_row = ctk.CTkFrame(conn_card, fg_color="transparent")
        status_row.grid(row=1, column=0, columnspan=4, sticky="ew", padx=18, pady=(0, 16))
        for col in range(3):
            status_row.grid_columnconfigure(col, weight=1)

        self.conn_dot, self.conn_val = self._create_status_pill(
            status_row, 0, "ESP32 Connection", "Disconnected", COLOR_NEUTRAL
        )
        self.sensor_dot, self.sensor_val = self._create_status_pill(
            status_row, 1, "Sensor Communication", "Unknown", COLOR_NEUTRAL
        )
        self.measure_dot, self.measure_val = self._create_status_pill(
            status_row, 2, "Measurement Status", "Idle", COLOR_NEUTRAL
        )

        # ---- Primary Maximum Height Display Card ----
        hero_card = ctk.CTkFrame(
            self,
            fg_color=BG_CARD,
            corner_radius=16,
            border_width=1,
            border_color=BORDER_SUBTLE,
        )
        hero_card.grid(row=2, column=0, sticky="nsew", padx=24, pady=10)
        hero_card.grid_columnconfigure((0, 1), weight=1)
        hero_card.grid_rowconfigure(1, weight=1)

        ctk.CTkLabel(
            hero_card,
            text="MAXIMUM HEIGHT REACHED  (RELATIVE TO START POSITION)",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=TEXT_MUTED,
        ).grid(row=0, column=0, columnspan=2, pady=(22, 4))

        # Large primary display in feet
        self.feet_label = ctk.CTkLabel(
            hero_card,
            text="0.00 ft",
            font=ctk.CTkFont(family="Segoe UI", size=82, weight="bold"),
            text_color=TEXT_PRIMARY,
        )
        self.feet_label.grid(row=1, column=0, columnspan=2, pady=(4, 2))

        self.target_label = ctk.CTkLabel(
            hero_card,
            text=f"Goal: {config.TARGET_HEIGHT_FT:.2f} ft  |  Throw or lift to begin",
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            text_color=TEXT_MUTED,
        )
        self.target_label.grid(row=2, column=0, columnspan=2, pady=(0, 10))

        # Secondary boxes: Metres and Centimetres
        meters_box = ctk.CTkFrame(hero_card, fg_color=BG_SUBCARD, corner_radius=12)
        meters_box.grid(row=3, column=0, sticky="ew", padx=(22, 8), pady=(0, 16))
        ctk.CTkLabel(
            meters_box,
            text="METRES",
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            text_color=TEXT_MUTED,
        ).pack(pady=(10, 2))
        self.meters_label = ctk.CTkLabel(
            meters_box,
            text="0.000 m",
            font=ctk.CTkFont(family="Consolas", size=24, weight="bold"),
            text_color=COLOR_INFO,
        )
        self.meters_label.pack(pady=(0, 12))

        cm_box = ctk.CTkFrame(hero_card, fg_color=BG_SUBCARD, corner_radius=12)
        cm_box.grid(row=3, column=1, sticky="ew", padx=(8, 22), pady=(0, 16))
        ctk.CTkLabel(
            cm_box,
            text="CENTIMETRES",
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            text_color=TEXT_MUTED,
        ).pack(pady=(10, 2))
        self.cm_label = ctk.CTkLabel(
            cm_box,
            text="0.0 cm",
            font=ctk.CTkFont(family="Consolas", size=24, weight="bold"),
            text_color=COLOR_INFO,
        )
        self.cm_label.pack(pady=(0, 12))

        # Diagnostic / Warning bar inside hero card
        self.notice_label = ctk.CTkLabel(
            hero_card,
            text="Connect to ESP32 over Wi-Fi, hold sensor stationary, and press Start.",
            font=ctk.CTkFont(family="Segoe UI", size=12),
            text_color=TEXT_MUTED,
            wraplength=660,
        )
        self.notice_label.grid(row=4, column=0, columnspan=2, padx=20, pady=(0, 16))

        # ---- Control Buttons ----
        ctrl_frame = ctk.CTkFrame(self, fg_color="transparent")
        ctrl_frame.grid(row=3, column=0, sticky="ew", padx=24, pady=(6, 22))
        ctrl_frame.grid_columnconfigure((0, 1, 2), weight=1)

        self.start_btn = ctk.CTkButton(
            ctrl_frame,
            text="Start",
            height=48,
            corner_radius=12,
            font=ctk.CTkFont(family="Segoe UI", size=16, weight="bold"),
            fg_color="#16A34A",
            hover_color="#15803D",
            command=self._on_start,
        )
        self.start_btn.grid(row=0, column=0, sticky="ew", padx=(0, 8))

        self.stop_btn = ctk.CTkButton(
            ctrl_frame,
            text="Stop",
            height=48,
            corner_radius=12,
            font=ctk.CTkFont(family="Segoe UI", size=16, weight="bold"),
            fg_color="#DC2626",
            hover_color="#B91C1C",
            command=self._on_stop,
        )
        self.stop_btn.grid(row=0, column=1, sticky="ew", padx=8)

        self.reset_btn = ctk.CTkButton(
            ctrl_frame,
            text="Reset",
            height=48,
            corner_radius=12,
            font=ctk.CTkFont(family="Segoe UI", size=16, weight="bold"),
            fg_color="#334155",
            hover_color="#475569",
            command=self._on_reset,
        )
        self.reset_btn.grid(row=0, column=2, sticky="ew", padx=(8, 0))

    def _create_status_pill(
        self, parent: ctk.CTkFrame, col: int, title: str, initial: str, color: str
    ) -> tuple[ctk.CTkLabel, ctk.CTkLabel]:
        pill = ctk.CTkFrame(parent, fg_color=BG_SUBCARD, corner_radius=10)
        pad_l = 0 if col == 0 else 6
        pad_r = 0 if col == 2 else 6
        pill.grid(row=0, column=col, sticky="ew", padx=(pad_l, pad_r))

        ctk.CTkLabel(
            pill,
            text=title.upper(),
            font=ctk.CTkFont(family="Segoe UI", size=10, weight="bold"),
            text_color=TEXT_MUTED,
        ).pack(anchor="w", padx=12, pady=(8, 0))

        row = ctk.CTkFrame(pill, fg_color="transparent")
        row.pack(anchor="w", padx=12, pady=(2, 8))

        dot = ctk.CTkLabel(
            row,
            text="●",
            font=ctk.CTkFont(size=13),
            text_color=color,
        )
        dot.pack(side="left", padx=(0, 6))

        val = ctk.CTkLabel(
            row,
            text=initial,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            text_color=TEXT_PRIMARY,
        )
        val.pack(side="left")
        return dot, val

    # ------------------------------------------------------------------
    # Button Callbacks
    # ------------------------------------------------------------------
    def _on_connect(self) -> None:
        ip = self.ip_entry.get().strip()
        if not ip:
            self._set_notice("Please enter a valid ESP32 IP address.", COLOR_WARN)
            return
        self.client.connect(ip, config.ESP32_TCP_PORT)
        self._conn_state = "CONNECTING"
        self._set_pill(self.conn_dot, self.conn_val, "Connecting...", COLOR_WARN)
        self._set_notice(f"Connecting to {ip}:{config.ESP32_TCP_PORT}...", COLOR_INFO)
        self._update_controls()

    def _on_disconnect(self) -> None:
        self.client.disconnect()
        self._conn_state = "DISCONNECTED"
        self._set_pill(self.conn_dot, self.conn_val, "Disconnected", COLOR_NEUTRAL)
        self._set_pill(self.sensor_dot, self.sensor_val, "Unknown", COLOR_NEUTRAL)
        self._set_notice("Disconnected from ESP32.", TEXT_MUTED)
        self._update_controls()

    def _on_start(self) -> None:
        if self.client.send_start():
            self._set_notice(
                "START sent — keep sensor stationary briefly to capture zero reference...",
                COLOR_INFO,
            )

    def _on_stop(self) -> None:
        if self.client.send_stop():
            self._set_notice("STOP sent — measurement paused, maximum height retained.", COLOR_WARN)

    def _on_reset(self) -> None:
        self._displayed_max_m = 0.0
        self._render_height(0.0)
        if self.client.is_connected:
            self.client.send_reset()
            self._set_notice("Result cleared. Ready for next measurement.", TEXT_MUTED)
        else:
            self._set_notice("Display cleared.", TEXT_MUTED)

    # ------------------------------------------------------------------
    # Event Queue Polling (main Tk thread)
    # ------------------------------------------------------------------
    def _poll_events(self) -> None:
        try:
            while True:
                event = self.client.events.get_nowait()
                self._handle_event(event)
        except queue.Empty:
            pass
        finally:
            self.after(config.UI_POLL_INTERVAL_MS, self._poll_events)

    def _handle_event(self, ev: ClientEvent) -> None:
        if ev.kind == "connection":
            self._conn_state = ev.status
            if ev.status == "CONNECTED":
                self._set_pill(self.conn_dot, self.conn_val, "Connected", COLOR_OK)
                self._set_notice(ev.message, COLOR_OK)
            elif ev.status == "CONNECTING":
                self._set_pill(self.conn_dot, self.conn_val, "Connecting...", COLOR_WARN)
                self._set_notice(ev.message, COLOR_INFO)
            elif ev.status == "RECONNECTING":
                self._set_pill(self.conn_dot, self.conn_val, "Reconnecting...", COLOR_WARN)
                self._set_notice(ev.message, COLOR_WARN)
            else:
                self._set_pill(self.conn_dot, self.conn_val, "Disconnected", COLOR_NEUTRAL)
                self._set_pill(self.sensor_dot, self.sensor_val, "Unknown", COLOR_NEUTRAL)
            self._update_controls()

        elif ev.kind == "telemetry" and ev.telemetry is not None:
            self._apply_telemetry(ev.telemetry)

        elif ev.kind == "ack":
            if not ev.ok:
                self._set_notice(f"ESP32 rejected {ev.cmd}: {ev.message}", COLOR_ERR)
            elif ev.message:
                self._set_notice(ev.message, COLOR_INFO)

    def _apply_telemetry(self, t: TelemetryData) -> None:
        self._measure_state = t.state
        self._sensor_ok = t.sensor_ok

        # Sensor communication badge
        if not t.sensor_ok:
            self._set_pill(self.sensor_dot, self.sensor_val, "I2C Error", COLOR_ERR)
        elif t.state == "CALIBRATING":
            self._set_pill(self.sensor_dot, self.sensor_val, "Calibrating...", COLOR_WARN)
        elif not t.valid:
            bad_label = "Saturated" if "saturated" in t.warning.lower() else "Invalid Reading"
            self._set_pill(self.sensor_dot, self.sensor_val, bad_label, COLOR_ERR)
        else:
            hz_str = f"{t.sensor} OK ({t.sample_hz:.0f} Hz)" if t.sample_hz > 1 else f"{t.sensor} OK"
            self._set_pill(self.sensor_dot, self.sensor_val, hz_str, COLOR_OK)

        # Measurement status badge
        state_map = {
            "CALIBRATING": ("Boot Calibrating", COLOR_WARN),
            "IDLE": ("Idle", COLOR_NEUTRAL),
            "INITIALIZING": ("Zeroing Ref...", COLOR_INFO),
            "MEASURING": ("Measuring", COLOR_OK),
            "STOPPED": ("Stopped (Held)", COLOR_WARN),
            "ERROR": ("Sensor Error", COLOR_ERR),
        }
        label, color = state_map.get(t.state, (t.state, COLOR_NEUTRAL))
        self._set_pill(self.measure_dot, self.measure_val, label, color)

        # Max height display: always reflect ESP32's monotonic max_height_m
        # (never decreases during MEASURING; resets cleanly on IDLE / new START)
        height_m = max(0.0, t.max_height_m)
        if t.state == "MEASURING":
            self._displayed_max_m = max(self._displayed_max_m, height_m)
        else:
            self._displayed_max_m = height_m
        self._render_height(self._displayed_max_m)

        # Warning / live status notice
        if t.warning:
            self._set_notice(f"Warning: {t.warning}", COLOR_ERR if not t.valid else COLOR_WARN)
        elif t.state == "CALIBRATING":
            self._set_notice("ESP32 boot calibration in progress — keep sensor still.", COLOR_WARN)
        elif t.state == "INITIALIZING":
            self._set_notice("Capturing zero-height reference — hold sensor stationary...", COLOR_INFO)
        elif t.state == "MEASURING":
            motion = "Stationary (ZUPT active)" if t.stationary else "Motion detected — tracking peak"
            self._set_notice(f"Live tracking from START position  |  {motion}", COLOR_OK)
        elif t.state == "STOPPED":
            self._set_notice("Measurement stopped. Maximum height retained. Press Start for a new run or Reset to clear.", COLOR_WARN)
        elif t.state == "IDLE":
            self._set_notice("Ready. Hold sensor still at your starting height and press Start.", TEXT_MUTED)

        self._update_controls()

    def _render_height(self, meters: float) -> None:
        feet = meters * config.METERS_TO_FEET
        cm = meters * config.METERS_TO_CM
        self.feet_label.configure(text=f"{feet:.2f} ft")
        self.meters_label.configure(text=f"{meters:.3f} m")
        self.cm_label.configure(text=f"{cm:.1f} cm")

        if meters < 0.02:
            self.target_label.configure(
                text=f"Goal: {config.TARGET_HEIGHT_FT:.2f} ft  |  Ready",
                text_color=TEXT_MUTED,
            )
        else:
            diff_ft = feet - config.TARGET_HEIGHT_FT
            if abs(diff_ft) <= 0.15:
                self.target_label.configure(
                    text=f"Goal: {config.TARGET_HEIGHT_FT:.2f} ft  |  {diff_ft:+.2f} ft (On Target!)",
                    text_color=COLOR_OK,
                )
            elif diff_ft < 0:
                self.target_label.configure(
                    text=f"Goal: {config.TARGET_HEIGHT_FT:.2f} ft  |  {abs(diff_ft):.2f} ft short",
                    text_color=COLOR_INFO,
                )
            else:
                self.target_label.configure(
                    text=f"Goal: {config.TARGET_HEIGHT_FT:.2f} ft  |  +{diff_ft:.2f} ft over",
                    text_color=COLOR_WARN,
                )

    def _set_pill(
        self, dot: ctk.CTkLabel, label: ctk.CTkLabel, text: str, color: str
    ) -> None:
        dot.configure(text_color=color)
        label.configure(text=text)

    def _set_notice(self, text: str, color: str) -> None:
        self.notice_label.configure(text=text, text_color=color)

    def _update_controls(self) -> None:
        connected = self._conn_state == "CONNECTED"
        active_conn = self._conn_state in ("CONNECTING", "CONNECTED", "RECONNECTING")

        self.connect_btn.configure(state="disabled" if active_conn else "normal")
        self.ip_entry.configure(state="disabled" if active_conn else "normal")
        self.disconnect_btn.configure(state="normal" if active_conn else "disabled")

        can_start = connected and self._sensor_ok and self._measure_state != "CALIBRATING"
        can_stop = connected and self._measure_state in ("MEASURING", "INITIALIZING")

        self.start_btn.configure(state="normal" if can_start else "disabled")
        self.stop_btn.configure(state="normal" if can_stop else "disabled")
        self.reset_btn.configure(state="normal")

    def _on_close(self) -> None:
        self.client.disconnect(silent=True)
        self.destroy()
