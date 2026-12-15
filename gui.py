"""Redesigned Arena Competition desktop interface for Five-Foot Throw."""

from __future__ import annotations

import os
from pathlib import Path
import queue
import random
import time
import tkinter as tk
from tkinter import filedialog, messagebox
from typing import Optional
import customtkinter as ctk

import config
from esp32_client import ClientEvent, ESP32Client, TelemetryData
from storage import (
    CompetitionSettings,
    CompetitionStore,
    ThrowRecord,
    load_settings,
    save_settings,
)
from widgets import HeightTowerGauge, SaveThrowDialog, SettingsDialog, THEMES


class SmartHeightTrackerApp(ctk.CTk):
    """Main desktop competition suite window."""

    def __init__(self) -> None:
        super().__init__()

        self.settings: CompetitionSettings = load_settings()
        self.store = CompetitionStore()
        self.client = ESP32Client()

        ctk.set_appearance_mode(self.settings.theme_mode)
        ctk.set_default_color_theme("blue")

        self.title(f"{config.APP_TITLE} — {config.APP_SUBTITLE}")
        self.geometry("1260x780")
        self.minsize(1040, 680)

        # Runtime state
        self._mode: str = "competition"  # "competition" | "test"
        self._view_mode: str = "leaderboard"  # "leaderboard" | "all"
        self._conn_state: str = "DISCONNECTED"
        self._measure_state: str = "IDLE"
        self._prev_measure_state: str = "IDLE"
        self._sensor_ok: bool = False
        self._sensor_name: str = "IMU"
        self._sample_hz: float = 0.0
        self._valid_reading: bool = True

        # Active / held throw state
        self._displayed_max_m: float = 0.0
        self._held_record: Optional[ThrowRecord] = None
        self._current_throw_saved: bool = False
        self._throw_prompted: bool = False
        self._saw_motion_in_run: bool = False
        self._settle_start_ts: Optional[float] = None
        self._active_dialog: Optional[ctk.CTkToplevel] = None
        self._sim_job: Optional[str] = None
        self._sim_running: bool = False

        # Search query string (preserved across theme switches)
        self._search_text: str = ""
        self._ip_text: str = self.settings.last_ip
        self._ui_cache: dict[str, object] = {}

        self._build_ui()
        self._apply_mode_styling()
        self._refresh_leaderboard()
        self._render_height(self._displayed_max_m, instant_gauge=True)
        self._update_controls()

        # Global keyboard shortcuts (ignored when typing in entry boxes)
        self.bind("<space>", self._kb_space)
        self.bind("<KeyPress-s>", self._kb_save)
        self.bind("<KeyPress-S>", self._kb_save)
        self.bind("<KeyPress-r>", self._kb_reset)
        self.bind("<KeyPress-R>", self._kb_reset)
        self.bind("<KeyPress-t>", self._kb_toggle_test)
        self.bind("<KeyPress-T>", self._kb_toggle_test)

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(config.UI_POLL_INTERVAL_MS, self._poll_events)

    @property
    def theme(self) -> dict[str, str]:
        return THEMES[self.settings.theme_mode]

    # ========================================================================
    #  UI CONSTRUCTION
    # ========================================================================
    def _build_ui(self) -> None:
        t = self.theme
        self._ui_cache.clear()
        self.configure(fg_color=t["bg_main"])

        # Clear any existing children (used when switching Dark/Light theme)
        for child in self.winfo_children():
            if not isinstance(child, ctk.CTkToplevel):
                child.destroy()

        self.grid_columnconfigure(0, weight=1)
        self.grid_rowconfigure(1, weight=1)

        # ---- 1. Top Command Header Bar ----
        header = ctk.CTkFrame(
            self,
            fg_color=t["bg_header"],
            corner_radius=0,
            height=66,
            border_width=0,
        )
        header.grid(row=0, column=0, sticky="ew")
        header.grid_columnconfigure(1, weight=1)

        # Subtle bottom hairline under header
        ctk.CTkFrame(header, fg_color=t["border"], height=1, corner_radius=0).place(
            relx=0, rely=1.0, relwidth=1.0, anchor="sw"
        )

        # Brand block (Left)
        brand = ctk.CTkFrame(header, fg_color="transparent")
        brand.grid(row=0, column=0, padx=(20, 12), pady=12, sticky="w")

        self.brand_badge = ctk.CTkLabel(
            brand,
            text=" 5FT ",
            font=ctk.CTkFont(family="Segoe UI", size=14, weight="bold"),
            fg_color=t["accent"],
            text_color="#FFFFFF",
            corner_radius=8,
            height=34,
            width=50,
        )
        self.brand_badge.pack(side="left", padx=(0, 12))

        title_stack = ctk.CTkFrame(brand, fg_color="transparent")
        title_stack.pack(side="left")
        ctk.CTkLabel(
            title_stack,
            text=config.APP_TITLE.upper(),
            font=ctk.CTkFont(family="Segoe UI", size=17, weight="bold"),
            text_color=t["text_primary"],
            anchor="w",
        ).pack(anchor="w")
        ctk.CTkLabel(
            title_stack,
            text="Student Height Competition Arena",
            font=ctk.CTkFont(family="Segoe UI", size=11),
            text_color=t["text_muted"],
            anchor="w",
        ).pack(anchor="w")

        # Mode Switcher Pill (Center) — crisp custom 2-button pill for perfect contrast in Dark & Light
        mode_pill = ctk.CTkFrame(
            header,
            fg_color=t["bg_well"],
            corner_radius=12,
            border_width=1,
            border_color=t["border_strong"],
        )
        mode_pill.grid(row=0, column=1, pady=12)

        self.comp_mode_btn = ctk.CTkButton(
            mode_pill,
            text="Competition Mode",
            width=148,
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            command=lambda: self._on_mode_changed("Competition Mode"),
        )
        self.comp_mode_btn.pack(side="left", padx=(3, 2), pady=3)

        self.test_mode_btn = ctk.CTkButton(
            mode_pill,
            text="Test Sensing",
            width=126,
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            command=lambda: self._on_mode_changed("Test Sensing"),
        )
        self.test_mode_btn.pack(side="left", padx=(2, 3), pady=3)

        # Wireless Connection & Quick Actions (Right)
        right_bar = ctk.CTkFrame(header, fg_color="transparent")
        right_bar.grid(row=0, column=2, padx=(12, 20), pady=12, sticky="e")

        self.ip_entry = ctk.CTkEntry(
            right_bar,
            width=136,
            height=34,
            placeholder_text="192.168.4.1",
            font=ctk.CTkFont(family="Consolas", size=13),
            fg_color=t["bg_well"],
            border_color=t["border_strong"],
            text_color=t["text_primary"],
        )
        self.ip_entry.insert(0, self._ip_text)
        self.ip_entry.pack(side="left", padx=(0, 6))

        self.connect_btn = ctk.CTkButton(
            right_bar,
            text="Connect",
            width=96,
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["brand"],
            hover_color=t["brand_hover"],
            text_color="#FFFFFF",
            command=self._on_connect_toggle,
        )
        self.connect_btn.pack(side="left", padx=(0, 8))

        self.settings_btn = ctk.CTkButton(
            right_bar,
            text="Settings",
            width=76,
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["neutral_btn"],
            hover_color=t["neutral_btn_hover"],
            text_color=t["text_primary"],
            command=self._open_settings,
        )
        self.settings_btn.pack(side="left", padx=(0, 6))

        theme_label = "Light" if self.settings.theme_mode == "dark" else "Dark"
        self.theme_btn = ctk.CTkButton(
            right_bar,
            text=theme_label,
            width=60,
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["neutral_btn"],
            hover_color=t["neutral_btn_hover"],
            text_color=t["text_primary"],
            command=self._toggle_theme,
        )
        self.theme_btn.pack(side="left")

        # ---- 2. Main 2-Column Arena Workspace ----
        workspace = ctk.CTkFrame(self, fg_color="transparent")
        workspace.grid(row=1, column=0, sticky="nsew", padx=20, pady=16)
        workspace.grid_columnconfigure(0, weight=53, uniform="cols")
        workspace.grid_columnconfigure(1, weight=47, uniform="cols")
        workspace.grid_rowconfigure(0, weight=1)

        self._build_stage_column(workspace)
        self._build_leaderboard_column(workspace)

    def _build_stage_column(self, parent: ctk.CTkFrame) -> None:
        t = self.theme
        stage = ctk.CTkFrame(parent, fg_color="transparent")
        stage.grid(row=0, column=0, sticky="nsew", padx=(0, 10))
        stage.grid_columnconfigure(0, weight=1)
        stage.grid_rowconfigure(2, weight=1)
        stage.grid_rowconfigure(3, weight=0, minsize=98)

        # ---- Row 0: Telemetry Micro-Status Strip ----
        status_strip = ctk.CTkFrame(stage, fg_color="transparent")
        status_strip.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        for col in range(3):
            status_strip.grid_columnconfigure(col, weight=1, uniform="pills")

        self.conn_dot, self.conn_val = self._create_status_pill(
            status_strip, 0, "ESP32 Link", "Disconnected", t["text_dim"]
        )
        self.sensor_dot, self.sensor_val = self._create_status_pill(
            status_strip, 1, "IMU Sensor", "Waiting...", t["text_dim"]
        )
        self.measure_dot, self.measure_val = self._create_status_pill(
            status_strip, 2, "Stage Status", "Idle", t["text_dim"]
        )

        # ---- Row 1: Dynamic Mode / Active Student Banner ----
        self.mode_banner = ctk.CTkFrame(
            stage,
            fg_color=t["bg_card"],
            corner_radius=12,
            border_width=1,
            border_color=t["border"],
            height=46,
        )
        self.mode_banner.grid(row=1, column=0, sticky="ew", pady=(0, 10))
        self.mode_banner.grid_columnconfigure(1, weight=1)

        self.mode_tag = ctk.CTkLabel(
            self.mode_banner,
            text="  OFFICIAL  ",
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            fg_color=t["accent"],
            text_color="#FFFFFF",
            corner_radius=7,
            height=24,
        )
        self.mode_tag.grid(row=0, column=0, padx=(12, 10), pady=10)

        self.banner_text = ctk.CTkLabel(
            self.mode_banner,
            text="Competition Mode — Throws will prompt to save Student Name & Height to sheet.",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=t["text_primary"],
            anchor="w",
        )
        self.banner_text.grid(row=0, column=1, sticky="ew", padx=(0, 12), pady=10)

        # ---- Row 2: Hero Scoreboard Card (Readout + Animated Height Gauge) ----
        self.hero_card = ctk.CTkFrame(
            stage,
            fg_color=t["bg_card"],
            corner_radius=18,
            border_width=2,
            border_color=t["border_strong"],
        )
        self.hero_card.grid(row=2, column=0, sticky="nsew", pady=(0, 12))
        self.hero_card.grid_columnconfigure(0, weight=64)
        self.hero_card.grid_columnconfigure(1, weight=36)
        self.hero_card.grid_rowconfigure(0, weight=1)

        # Left side of Hero Card: Student Hold Pill + Huge Feet + cm/m Subcards
        readout_col = ctk.CTkFrame(self.hero_card, fg_color="transparent")
        readout_col.grid(row=0, column=0, sticky="nsew", padx=(22, 10), pady=18)
        readout_col.grid_columnconfigure(0, weight=1)
        readout_col.grid_rowconfigure(2, weight=1)

        self.stage_caption = ctk.CTkLabel(
            readout_col,
            text="MAXIMUM THROW HEIGHT",
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            text_color=t["text_muted"],
            anchor="w",
        )
        self.stage_caption.grid(row=0, column=0, sticky="w")

        # Held Student Showcase Banner (fixed height so text changes never push buttons below)
        self.student_hold_card = ctk.CTkFrame(
            readout_col,
            fg_color=t["bg_subcard"],
            corner_radius=10,
            border_width=1,
            border_color=t["border"],
            height=68,
        )
        self.student_hold_card.grid(row=1, column=0, sticky="ew", pady=(8, 4))
        self.student_hold_card.grid_propagate(False)
        self.student_hold_card.grid_columnconfigure(0, weight=1)

        self.held_student_name = ctk.CTkLabel(
            self.student_hold_card,
            text="Ready for Next Throw",
            font=ctk.CTkFont(family="Segoe UI", size=16, weight="bold"),
            text_color=t["text_secondary"],
            anchor="w",
        )
        self.held_student_name.grid(row=0, column=0, sticky="w", padx=14, pady=(8, 0))

        self.held_student_meta = ctk.CTkLabel(
            self.student_hold_card,
            text="Hold ball stationary, press Start Throw, then toss!",
            font=ctk.CTkFont(family="Segoe UI", size=11),
            text_color=t["text_muted"],
            anchor="w",
            justify="left",
            wraplength=310,
        )
        self.held_student_meta.grid(row=1, column=0, sticky="ew", padx=14, pady=(0, 8))

        # Giant Feet Hero Number
        feet_wrap = ctk.CTkFrame(readout_col, fg_color="transparent")
        feet_wrap.grid(row=2, column=0, sticky="w", pady=(6, 0))

        self.feet_value_label = ctk.CTkLabel(
            feet_wrap,
            text="0.00",
            font=ctk.CTkFont(family="Segoe UI", size=82, weight="bold"),
            text_color=t["text_primary"],
        )
        self.feet_value_label.pack(side="left", anchor="s")

        self.feet_unit_label = ctk.CTkLabel(
            feet_wrap,
            text=" ft",
            font=ctk.CTkFont(family="Segoe UI", size=28, weight="bold"),
            text_color=t["text_muted"],
        )
        self.feet_unit_label.pack(side="left", anchor="s", pady=(0, 14))

        # Target Feedback Pill
        self.target_feedback_pill = ctk.CTkLabel(
            readout_col,
            text=f"  Goal: {self.settings.target_height_ft:.2f} ft  ·  Ready  ",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["bg_subcard"],
            text_color=t["text_muted"],
            corner_radius=8,
            height=30,
        )
        self.target_feedback_pill.grid(row=3, column=0, sticky="w", pady=(2, 14))

        # Dual Metric Cards: CENTIMETERS (prominent) + METERS
        metric_row = ctk.CTkFrame(readout_col, fg_color="transparent")
        metric_row.grid(row=4, column=0, sticky="ew")
        metric_row.grid_columnconfigure((0, 1), weight=1, uniform="metrics")

        cm_card = ctk.CTkFrame(
            metric_row,
            fg_color=t["bg_subcard"],
            corner_radius=12,
            border_width=1,
            border_color=t["border"],
        )
        cm_card.grid(row=0, column=0, sticky="ew", padx=(0, 6))
        ctk.CTkLabel(
            cm_card,
            text="CENTIMETERS",
            font=ctk.CTkFont(family="Segoe UI", size=10, weight="bold"),
            text_color=t["text_muted"],
        ).pack(anchor="w", padx=14, pady=(10, 0))
        self.cm_label = ctk.CTkLabel(
            cm_card,
            text="0.0 cm",
            font=ctk.CTkFont(family="Consolas", size=26, weight="bold"),
            text_color=t["sky"],
        )
        self.cm_label.pack(anchor="w", padx=14, pady=(0, 10))

        m_card = ctk.CTkFrame(
            metric_row,
            fg_color=t["bg_subcard"],
            corner_radius=12,
            border_width=1,
            border_color=t["border"],
        )
        m_card.grid(row=0, column=1, sticky="ew", padx=(6, 0))
        ctk.CTkLabel(
            m_card,
            text="METERS",
            font=ctk.CTkFont(family="Segoe UI", size=10, weight="bold"),
            text_color=t["text_muted"],
        ).pack(anchor="w", padx=14, pady=(10, 0))
        self.meters_label = ctk.CTkLabel(
            m_card,
            text="0.000 m",
            font=ctk.CTkFont(family="Consolas", size=26, weight="bold"),
            text_color=t["text_secondary"],
        )
        self.meters_label.pack(anchor="w", padx=14, pady=(0, 10))

        # Live notice line (fixed 2-line height so 1-line/2-line text changes never shift layout)
        self.notice_label = ctk.CTkLabel(
            readout_col,
            text="Connect to ESP32 over Wi-Fi (or use Settings -> Simulate Throw to preview).",
            font=ctk.CTkFont(family="Segoe UI", size=11),
            text_color=t["text_muted"],
            anchor="nw",
            height=34,
            wraplength=390,
            justify="left",
        )
        self.notice_label.grid(row=5, column=0, sticky="ew", pady=(10, 0))

        # Right side of Hero Card: Live Vertical Altitude Tower Gauge
        gauge_wrap = ctk.CTkFrame(self.hero_card, fg_color="transparent")
        gauge_wrap.grid(row=0, column=1, sticky="nsew", padx=(4, 16), pady=16)
        gauge_wrap.grid_columnconfigure(0, weight=1)
        gauge_wrap.grid_rowconfigure(0, weight=1)

        self.gauge = HeightTowerGauge(
            gauge_wrap,
            theme=t,
            target_ft=self.settings.target_height_ft,
            tolerance_ft=self.settings.target_tolerance_ft,
        )
        self.gauge.grid(row=0, column=0, sticky="nsew")

        # ---- Row 3: Tactile Primary Action Controls (locked geometry, zero jitter) ----
        ctrl_card = ctk.CTkFrame(
            stage,
            fg_color=t["bg_card"],
            corner_radius=14,
            border_width=1,
            border_color=t["border"],
            height=96,
        )
        ctrl_card.grid(row=3, column=0, sticky="ew")
        ctrl_card.grid_propagate(False)
        ctrl_card.grid_columnconfigure(0, weight=2, uniform="ctrl_btns")
        ctrl_card.grid_columnconfigure(1, weight=1, uniform="ctrl_btns")
        ctrl_card.grid_columnconfigure(2, weight=2, uniform="ctrl_btns")
        ctrl_card.grid_columnconfigure(3, weight=1, uniform="ctrl_btns")

        self.start_btn = ctk.CTkButton(
            ctrl_card,
            text="Start Throw",
            width=10,
            height=48,
            corner_radius=11,
            font=ctk.CTkFont(family="Segoe UI", size=15, weight="bold"),
            fg_color=t["accent"],
            hover_color=t["accent_hover"],
            text_color="#FFFFFF",
            command=self._on_start,
        )
        self.start_btn.grid(row=0, column=0, sticky="ew", padx=(14, 6), pady=(14, 6))

        self.stop_btn = ctk.CTkButton(
            ctrl_card,
            text="Stop",
            width=10,
            height=48,
            corner_radius=11,
            font=ctk.CTkFont(family="Segoe UI", size=14, weight="bold"),
            fg_color=t["danger"],
            hover_color=t["danger_hover"],
            text_color="#FFFFFF",
            command=self._on_stop,
        )
        self.stop_btn.grid(row=0, column=1, sticky="ew", padx=6, pady=(14, 6))

        self.save_btn = ctk.CTkButton(
            ctrl_card,
            text="Save Student Throw",
            width=10,
            height=48,
            corner_radius=11,
            font=ctk.CTkFont(family="Segoe UI", size=14, weight="bold"),
            fg_color=t["brand"],
            hover_color=t["brand_hover"],
            text_color="#FFFFFF",
            command=self._on_manual_save_click,
        )
        self.save_btn.grid(row=0, column=2, sticky="ew", padx=6, pady=(14, 6))

        self.reset_btn = ctk.CTkButton(
            ctrl_card,
            text="Reset",
            width=10,
            height=48,
            corner_radius=11,
            font=ctk.CTkFont(family="Segoe UI", size=14, weight="bold"),
            fg_color=t["neutral_btn"],
            hover_color=t["neutral_btn_hover"],
            text_color=t["text_primary"],
            command=self._on_reset,
        )
        self.reset_btn.grid(row=0, column=3, sticky="ew", padx=(6, 14), pady=(14, 6))

        # Shortcut legend
        ctk.CTkLabel(
            ctrl_card,
            text="Shortcuts:  Space = Start / Stop    ·    S = Save Throw    ·    R = Reset    ·    T = Toggle Test Sensing",
            font=ctk.CTkFont(family="Segoe UI", size=10),
            text_color=t["text_dim"],
        ).grid(row=1, column=0, columnspan=4, pady=(0, 10))

    def _build_leaderboard_column(self, parent: ctk.CTkFrame) -> None:
        t = self.theme
        right = ctk.CTkFrame(parent, fg_color="transparent")
        right.grid(row=0, column=1, sticky="nsew", padx=(10, 0))
        right.grid_columnconfigure(0, weight=1)
        right.grid_rowconfigure(1, weight=1)

        # ---- Row 0: 3 Compact Competition KPI Cards ----
        kpi_strip = ctk.CTkFrame(right, fg_color="transparent")
        kpi_strip.grid(row=0, column=0, sticky="ew", pady=(0, 10))
        for col in range(3):
            kpi_strip.grid_columnconfigure(col, weight=1, uniform="kpis")

        self.kpi_count_val, self.kpi_count_sub = self._create_kpi_card(
            kpi_strip, 0, "PARTICIPANTS", "0 Students", "0 official throws"
        )
        self.kpi_leader_val, self.kpi_leader_sub = self._create_kpi_card(
            kpi_strip, 1, "CURRENT LEADER", "—", "Waiting for first throw"
        )
        self.kpi_goal_val, self.kpi_goal_sub = self._create_kpi_card(
            kpi_strip,
            2,
            "CHALLENGE GOAL",
            f"{self.settings.target_height_ft:.2f} ft",
            "Click Settings to change",
            on_click=self._open_settings,
        )

        # ---- Row 1: Main Student Sheet & Leaderboard Card ----
        lb_card = ctk.CTkFrame(
            right,
            fg_color=t["bg_card"],
            corner_radius=16,
            border_width=1,
            border_color=t["border"],
        )
        lb_card.grid(row=1, column=0, sticky="nsew")
        lb_card.grid_columnconfigure(0, weight=1)
        lb_card.grid_rowconfigure(3, weight=1)

        # Toolbar Row 0: Title + Search
        top_bar = ctk.CTkFrame(lb_card, fg_color="transparent")
        top_bar.grid(row=0, column=0, sticky="ew", padx=16, pady=(14, 8))
        top_bar.grid_columnconfigure(0, weight=1)

        ctk.CTkLabel(
            top_bar,
            text="STUDENT COMPETITION SHEET",
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            text_color=t["text_primary"],
            anchor="w",
        ).grid(row=0, column=0, sticky="w")

        self.search_entry = ctk.CTkEntry(
            top_bar,
            width=210,
            height=32,
            placeholder_text="Search student or class...",
            font=ctk.CTkFont(family="Segoe UI", size=12),
            fg_color=t["bg_well"],
            border_color=t["border_strong"],
            text_color=t["text_primary"],
        )
        if self._search_text:
            self.search_entry.insert(0, self._search_text)
        self.search_entry.bind("<KeyRelease>", self._on_search_change)
        self.search_entry.grid(row=0, column=1, sticky="e")

        # Toolbar Row 1: View Toggle + Sort Selector
        filter_bar = ctk.CTkFrame(lb_card, fg_color="transparent")
        filter_bar.grid(row=1, column=0, sticky="ew", padx=16, pady=(0, 8))
        filter_bar.grid_columnconfigure(0, weight=1)

        view_pill = ctk.CTkFrame(
            filter_bar,
            fg_color=t["bg_well"],
            corner_radius=9,
            border_width=1,
            border_color=t["border"],
        )
        view_pill.grid(row=0, column=0, sticky="w")

        self.lb_view_btn = ctk.CTkButton(
            view_pill,
            text="Leaderboard (Best)",
            width=132,
            height=28,
            corner_radius=7,
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            command=lambda: self._on_view_mode_change("Leaderboard (Best)"),
        )
        self.lb_view_btn.pack(side="left", padx=(2, 1), pady=2)

        self.all_view_btn = ctk.CTkButton(
            view_pill,
            text="All Throws",
            width=88,
            height=28,
            corner_radius=7,
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            command=lambda: self._on_view_mode_change("All Throws"),
        )
        self.all_view_btn.pack(side="left", padx=(1, 2), pady=2)
        self._style_view_buttons()

        sort_options = self._sort_option_labels()
        self.sort_menu = ctk.CTkOptionMenu(
            filter_bar,
            values=list(sort_options.values()),
            height=30,
            width=165,
            corner_radius=8,
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            fg_color=t["bg_subcard"],
            button_color=t["neutral_btn"],
            button_hover_color=t["neutral_btn_hover"],
            text_color=t["text_primary"],
            command=self._on_sort_change,
        )
        self.sort_menu.set(sort_options[self.settings.ranking_mode])
        self.sort_menu.grid(row=0, column=1, sticky="e")

        # Column Header Strip
        col_hdr = ctk.CTkFrame(lb_card, fg_color=t["bg_well"], corner_radius=8, height=30)
        col_hdr.grid(row=2, column=0, sticky="ew", padx=16, pady=(0, 6))
        col_hdr.grid_columnconfigure(0, minsize=40)
        col_hdr.grid_columnconfigure(1, weight=1)
        col_hdr.grid_columnconfigure(2, minsize=82)
        col_hdr.grid_columnconfigure(3, minsize=90)
        col_hdr.grid_columnconfigure(4, minsize=76)
        col_hdr.grid_columnconfigure(5, minsize=34)

        hdr_specs = [
            (0, "#", "center"),
            (1, "STUDENT", "w"),
            (2, "FEET (ft)", "e"),
            (3, "CM", "e"),
            (4, "DIFF", "e"),
        ]
        for idx, text, anchor in hdr_specs:
            ctk.CTkLabel(
                col_hdr,
                text=text,
                font=ctk.CTkFont(family="Segoe UI", size=10, weight="bold"),
                text_color=t["text_dim"],
                anchor=anchor,
            ).grid(row=0, column=idx, sticky="ew", padx=6, pady=5)

        # Scrollable Student List
        self.list_scroll = ctk.CTkScrollableFrame(
            lb_card,
            fg_color="transparent",
            scrollbar_button_color=t["border_strong"],
            scrollbar_button_hover_color=t["text_dim"],
        )
        self.list_scroll.grid(row=3, column=0, sticky="nsew", padx=12, pady=(0, 8))
        self.list_scroll.grid_columnconfigure(0, weight=1)

        # Footer Sheet Actions Bar
        sheet_footer = ctk.CTkFrame(
            lb_card,
            fg_color=t["bg_subcard"],
            corner_radius=12,
            border_width=1,
            border_color=t["border"],
        )
        sheet_footer.grid(row=4, column=0, sticky="ew", padx=16, pady=(0, 14))
        sheet_footer.grid_columnconfigure(0, weight=1)

        self.sync_label = ctk.CTkLabel(
            sheet_footer,
            text="Auto-saved to Excel (.xlsx) & CSV",
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            text_color=t["accent"],
            anchor="w",
        )
        self.sync_label.grid(row=0, column=0, sticky="w", padx=12, pady=(10, 6))

        btn_strip = ctk.CTkFrame(sheet_footer, fg_color="transparent")
        btn_strip.grid(row=1, column=0, sticky="ew", padx=12, pady=(0, 10))
        btn_strip.grid_columnconfigure((0, 1, 2), weight=1)

        ctk.CTkButton(
            btn_strip,
            text="Open Excel Sheet",
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["accent"],
            hover_color=t["accent_hover"],
            text_color="#FFFFFF",
            command=self._open_excel_sheet,
        ).grid(row=0, column=0, sticky="ew", padx=(0, 6))

        ctk.CTkButton(
            btn_strip,
            text="Export Copy...",
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["brand"],
            hover_color=t["brand_hover"],
            text_color="#FFFFFF",
            command=self._export_copy,
        ).grid(row=0, column=1, sticky="ew", padx=6)

        ctk.CTkButton(
            btn_strip,
            text="New Session",
            height=34,
            corner_radius=9,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            fg_color=t["neutral_btn"],
            hover_color=t["danger_hover"],
            text_color=t["text_primary"],
            command=self._on_new_session,
        ).grid(row=0, column=2, sticky="ew", padx=(6, 0))

    def _create_status_pill(
        self, parent: ctk.CTkFrame, col: int, title: str, initial: str, color: str
    ) -> tuple[ctk.CTkLabel, ctk.CTkLabel]:
        t = self.theme
        pill = ctk.CTkFrame(
            parent,
            fg_color=t["bg_card"],
            corner_radius=12,
            border_width=1,
            border_color=t["border"],
        )
        pad_l = 0 if col == 0 else 5
        pad_r = 0 if col == 2 else 5
        pill.grid(row=0, column=col, sticky="ew", padx=(pad_l, pad_r))

        ctk.CTkLabel(
            pill,
            text=title.upper(),
            font=ctk.CTkFont(family="Segoe UI", size=9, weight="bold"),
            text_color=t["text_dim"],
        ).pack(anchor="w", padx=12, pady=(8, 0))

        row = ctk.CTkFrame(pill, fg_color="transparent")
        row.pack(anchor="w", padx=12, pady=(1, 8))

        dot = ctk.CTkLabel(row, text="●", font=ctk.CTkFont(size=12), text_color=color)
        dot.pack(side="left", padx=(0, 6))

        val = ctk.CTkLabel(
            row,
            text=initial,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=t["text_primary"],
        )
        val.pack(side="left")
        return dot, val

    def _create_kpi_card(
        self,
        parent: ctk.CTkFrame,
        col: int,
        title: str,
        value: str,
        subtitle: str,
        on_click: Optional[callable] = None,
    ) -> tuple[ctk.CTkLabel, ctk.CTkLabel]:
        t = self.theme
        card = ctk.CTkFrame(
            parent,
            fg_color=t["bg_card"],
            corner_radius=12,
            border_width=1,
            border_color=t["border"],
            cursor="hand2" if on_click else "",
        )
        pad_l = 0 if col == 0 else 5
        pad_r = 0 if col == 2 else 5
        card.grid(row=0, column=col, sticky="ew", padx=(pad_l, pad_r))

        lbl_t = ctk.CTkLabel(
            card,
            text=title,
            font=ctk.CTkFont(family="Segoe UI", size=9, weight="bold"),
            text_color=t["text_dim"],
        )
        lbl_t.pack(anchor="w", padx=12, pady=(8, 0))

        lbl_v = ctk.CTkLabel(
            card,
            text=value,
            font=ctk.CTkFont(family="Segoe UI", size=15, weight="bold"),
            text_color=t["text_primary"],
        )
        lbl_v.pack(anchor="w", padx=12, pady=(1, 0))

        lbl_s = ctk.CTkLabel(
            card,
            text=subtitle,
            font=ctk.CTkFont(family="Segoe UI", size=10),
            text_color=t["text_muted"],
        )
        lbl_s.pack(anchor="w", padx=12, pady=(0, 8))

        if on_click:
            for w in (card, lbl_t, lbl_v, lbl_s):
                w.bind("<Button-1>", lambda _e: on_click())

        return lbl_v, lbl_s

    def _sort_option_labels(self) -> dict[str, str]:
        return {
            "closest": f"Closest to {self.settings.target_height_ft:.2f} ft",
            "highest": "Highest Throw",
            "latest": "Latest First",
        }

    # ========================================================================
    #  MODE & THEME VISUAL UPDATES
    # ========================================================================
    def _style_view_buttons(self) -> None:
        t = self.theme
        if self._view_mode == "leaderboard":
            self.lb_view_btn.configure(fg_color=t["brand"], hover_color=t["brand_hover"], text_color="#FFFFFF")
            self.all_view_btn.configure(fg_color="transparent", hover_color=t["bg_subcard"], text_color=t["text_muted"])
        else:
            self.lb_view_btn.configure(fg_color="transparent", hover_color=t["bg_subcard"], text_color=t["text_muted"])
            self.all_view_btn.configure(fg_color=t["brand"], hover_color=t["brand_hover"], text_color="#FFFFFF")

    def _apply_mode_styling(self) -> None:
        t = self.theme
        is_test = self._mode == "test"

        self._ui_cache.pop("held_banner", None)
        self._ui_cache.pop("height_render", None)
        self._ui_cache.pop("start_btn", None)
        self._ui_cache.pop("stop_btn", None)
        self._ui_cache.pop("save_btn", None)

        if is_test:
            self.comp_mode_btn.configure(fg_color="transparent", hover_color=t["bg_subcard"], text_color=t["text_muted"])
            self.test_mode_btn.configure(fg_color=t["warn"], hover_color=t["warn_hover"], text_color="#FFFFFF")
            self.brand_badge.configure(fg_color=t["warn"])
            self.mode_banner.configure(fg_color=t["warn_soft"], border_color=t["warn"])
            self.mode_tag.configure(text="  TEST MODE  ", fg_color=t["warn"])
            self.banner_text.configure(
                text="Test Sensing Only — Live throw readings are NOT saved to the student sheet.",
                text_color=t["warn"] if self.settings.theme_mode == "dark" else t["text_primary"],
            )
            self.hero_card.configure(border_color=t["warn"])
            self.stage_caption.configure(text="TEST SENSING PEAK  (NOT RECORDED)", text_color=t["warn"])
            self.student_hold_card.configure(fg_color=t["warn_soft"], border_color=t["warn"])
            self.held_student_name.configure(
                text="Practice / Sensor Test",
                text_color=t["warn"] if self.settings.theme_mode == "dark" else t["text_primary"],
            )
            self.held_student_meta.configure(
                text="Verify sensor readings here — switch to Competition Mode to record.",
                text_color=t["text_secondary"],
            )
        else:
            self.comp_mode_btn.configure(fg_color=t["accent"], hover_color=t["accent_hover"], text_color="#FFFFFF")
            self.test_mode_btn.configure(fg_color="transparent", hover_color=t["bg_subcard"], text_color=t["text_muted"])
            self.brand_badge.configure(fg_color=t["accent"])
            self.mode_banner.configure(fg_color=t["bg_card"], border_color=t["border"])
            self.mode_tag.configure(text="  OFFICIAL  ", fg_color=t["accent"])
            self.banner_text.configure(
                text="Competition Mode — Throws automatically hold & prompt to record student details.",
                text_color=t["text_primary"],
            )
            self.hero_card.configure(border_color=t["border_strong"])
            self.stage_caption.configure(text="MAXIMUM THROW HEIGHT", text_color=t["text_muted"])
            self._render_held_student_banner()

        show_target = self.settings.ranking_mode != "highest"
        self.gauge.set_config(
            target_ft=self.settings.target_height_ft,
            tolerance_ft=self.settings.target_tolerance_ft,
            show_target=show_target,
            test_mode=is_test,
        )
        self._render_height(self._displayed_max_m)
        self._update_controls()

    def _render_held_student_banner(self) -> None:
        if self._mode == "test":
            return
        t = self.theme
        if self._held_record is not None:
            rec = self._held_record
            key = ("held", rec.record_id, rec.attempt, self.settings.theme_mode)
        elif self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M and not self._current_throw_saved:
            key = ("captured", self.settings.theme_mode)
        else:
            key = ("ready", self.settings.theme_mode)

        if self._ui_cache.get("held_banner") == key:
            return
        self._ui_cache["held_banner"] = key

        if self._held_record is not None:
            rec = self._held_record
            cls_part = f"  ·  {rec.class_section}" if rec.class_section else ""
            self.student_hold_card.configure(fg_color=t["accent_soft"], border_color=t["accent"])
            self.held_student_name.configure(
                text=f"HOLDING:  {rec.student_name}{cls_part}",
                text_color=t["text_primary"],
            )
            self.held_student_meta.configure(
                text=f"Attempt #{rec.attempt}  ·  {rec.height_ft:.2f} ft ({rec.height_cm:.1f} cm)  ·  Saved to sheet",
                text_color=t["text_secondary"],
            )
        elif self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M and not self._current_throw_saved:
            self.student_hold_card.configure(fg_color=t["sky_soft"], border_color=t["sky"])
            self.held_student_name.configure(
                text="Throw Captured — Waiting to Save",
                text_color=t["text_primary"],
            )
            self.held_student_meta.configure(
                text="Click 'Save Student Throw' (or press S) to assign a student name & record to sheet.",
                text_color=t["text_secondary"],
            )
        else:
            self.student_hold_card.configure(fg_color=t["bg_subcard"], border_color=t["border"])
            self.held_student_name.configure(
                text="Ready for Next Throw",
                text_color=t["text_secondary"],
            )
            self.held_student_meta.configure(
                text="Hold ball stationary, press Start Throw, toss, then enter student's name.",
                text_color=t["text_muted"],
            )

    def _on_mode_changed(self, value: str) -> None:
        new_mode = "test" if "Test" in value else "competition"
        if new_mode == self._mode:
            return
        self._mode = new_mode
        # Reset unrecorded display when switching cleanly
        self._throw_prompted = False
        self._settle_start_ts = None
        self._apply_mode_styling()

    def _toggle_theme(self) -> None:
        self._ip_text = self.ip_entry.get().strip() or self.settings.last_ip
        self._search_text = self.search_entry.get()
        self.settings.theme_mode = "light" if self.settings.theme_mode == "dark" else "dark"
        save_settings(self.settings)
        ctk.set_appearance_mode(self.settings.theme_mode)

        self._build_ui()
        self._apply_mode_styling()
        self._refresh_leaderboard()
        self._render_height(self._displayed_max_m, instant_gauge=True)
        self._sync_connection_pills()
        self._update_controls()

    # ========================================================================
    #  CONNECTION & THROW CONTROLS
    # ========================================================================
    def _on_connect_toggle(self) -> None:
        active = self._conn_state in ("CONNECTING", "CONNECTED", "RECONNECTING")
        if active:
            self.client.disconnect()
            self._conn_state = "DISCONNECTED"
            self._sensor_ok = False
            self._sync_connection_pills()
            self._set_notice("Disconnected from ESP32.", self.theme["text_muted"])
            self._update_controls()
            return

        ip = self.ip_entry.get().strip()
        if not ip:
            self._set_notice("Please enter a valid ESP32 IP address (e.g. 192.168.4.1).", self.theme["warn"])
            return

        self._ip_text = ip
        self.settings.last_ip = ip
        save_settings(self.settings)
        self.client.connect(ip, config.ESP32_TCP_PORT)
        self._conn_state = "CONNECTING"
        self._sync_connection_pills()
        self._set_notice(f"Connecting to {ip}:{config.ESP32_TCP_PORT}...", self.theme["sky"])
        self._update_controls()

    def _on_start(self) -> None:
        self._cancel_simulation()
        if not self.client.is_connected:
            self._set_notice(
                "ESP32 not connected. Connect above or open Settings -> Simulate Throw to preview.",
                self.theme["warn"],
            )
            return

        self._held_record = None
        self._current_throw_saved = False
        self._throw_prompted = False
        self._saw_motion_in_run = False
        self._settle_start_ts = None
        self._displayed_max_m = 0.0
        self._render_height(0.0, instant_gauge=True)
        self._render_held_student_banner()

        if self.client.send_start():
            mode_word = "TEST" if self._mode == "test" else "OFFICIAL THROW"
            self._set_notice(
                f"{mode_word} started — hold ball stationary briefly to zero, then throw!",
                self.theme["sky"],
            )

    def _on_stop(self) -> None:
        if self._sim_running:
            self._finish_simulation()
            return
        if self.client.send_stop():
            self._set_notice("Measurement stopped — maximum height held.", self.theme["warn"])
            if (
                self._mode == "competition"
                and self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M
                and not self._current_throw_saved
                and not self._throw_prompted
            ):
                self._throw_prompted = True
                self.after(220, self._open_save_dialog)

    def _on_reset(self) -> None:
        self._cancel_simulation()
        self._held_record = None
        self._current_throw_saved = False
        self._throw_prompted = False
        self._saw_motion_in_run = False
        self._settle_start_ts = None
        self._displayed_max_m = 0.0
        self._render_height(0.0, instant_gauge=True)
        self._render_held_student_banner()
        if self.client.is_connected:
            self.client.send_reset()
            self._set_notice("Cleared. Ready for next throw.", self.theme["text_muted"])
        else:
            self._set_notice("Display cleared.", self.theme["text_muted"])
        self._update_controls()

    def _on_manual_save_click(self) -> None:
        if self._mode == "test":
            return
        if self._displayed_max_m < config.MIN_RECORDABLE_HEIGHT_M:
            self._set_notice("No throw height captured yet to save.", self.theme["warn"])
            return
        self._open_save_dialog()

    # ========================================================================
    #  SAVE DIALOG & STUDENT RECORDING
    # ========================================================================
    def _would_be_new_leader(self, height_m: float) -> bool:
        if not self.store.records:
            return True
        feet = height_m * config.METERS_TO_FEET
        lb = self.store.leaderboard_best(
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
        )
        if not lb:
            return True
        top = lb[0][0]
        if self.settings.ranking_mode == "highest":
            return height_m > top.height_m
        if self.settings.ranking_mode == "closest":
            return abs(feet - self.settings.target_height_ft) < abs(top.height_ft - self.settings.target_height_ft)
        return False

    def _open_save_dialog(self) -> None:
        if self._mode == "test":
            return
        if self._active_dialog is not None and self._active_dialog.winfo_exists():
            self._active_dialog.focus_set()
            return

        height_m = self._displayed_max_m
        if height_m < config.MIN_RECORDABLE_HEIGHT_M:
            return

        initial_name = self._held_record.student_name if self._held_record else ""
        initial_cls = self._held_record.class_section if self._held_record else ""

        self._active_dialog = SaveThrowDialog(
            master=self,
            theme=self.theme,
            height_m=height_m,
            target_ft=self.settings.target_height_ft,
            tolerance_ft=self.settings.target_tolerance_ft,
            ranking_mode=self.settings.ranking_mode,
            recent_students=self.store.unique_students(),
            is_new_leader=self._would_be_new_leader(height_m),
            on_save=lambda name, cls, reset_after: self._commit_student_throw(
                name, cls, height_m, reset_after
            ),
            initial_name=initial_name,
            initial_class=initial_cls,
        )

    def _commit_student_throw(
        self,
        student_name: str,
        class_section: str,
        height_m: float,
        reset_after: bool,
    ) -> None:
        rec = self.store.add_record(
            student_name=student_name,
            class_section=class_section,
            height_m=height_m,
            sensor=self._sensor_name,
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
        )
        self._current_throw_saved = True
        self._refresh_leaderboard()

        if reset_after:
            self._on_reset()
            self._set_notice(
                f"Saved {rec.student_name} ({rec.height_ft:.2f} ft / {rec.height_cm:.1f} cm). Ready for next throw!",
                self.theme["accent"],
            )
        else:
            self._held_record = rec
            self._displayed_max_m = rec.height_m
            self._render_height(rec.height_m)
            self._render_held_student_banner()
            self._set_notice(
                f"Saved & holding {rec.student_name} — {rec.height_ft:.2f} ft ({rec.height_cm:.1f} cm) on Excel & CSV sheet.",
                self.theme["accent"],
            )
        self._update_controls()

    # ========================================================================
    #  SETTINGS & DRY-RUN SIMULATOR
    # ========================================================================
    def _open_settings(self) -> None:
        if self._active_dialog is not None and self._active_dialog.winfo_exists():
            self._active_dialog.focus_set()
            return
        self._active_dialog = SettingsDialog(
            master=self,
            theme=self.theme,
            settings=self.settings,
            on_apply=self._apply_settings,
            on_simulate_throw=self._start_simulation,
        )

    def _apply_settings(self, updated: CompetitionSettings) -> None:
        self.settings = updated
        save_settings(self.settings)
        self.store.sync(
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
        )
        # Update sort dropdown labels (e.g. if target changed from 5.00 ft to 6.00 ft)
        sort_options = self._sort_option_labels()
        self.sort_menu.configure(values=list(sort_options.values()))
        self.sort_menu.set(sort_options[self.settings.ranking_mode])

        self._apply_mode_styling()
        self._refresh_leaderboard()
        self._set_notice(
            f"Settings updated — Target: {self.settings.target_height_ft:.2f} ft (±{self.settings.target_tolerance_ft:.2f} ft).",
            self.theme["accent"],
        )

    def _start_simulation(self) -> None:
        """Simulate a realistic upward throw & catch-lock without needing an ESP32."""
        self._cancel_simulation()
        self._sim_running = True
        self._held_record = None
        self._current_throw_saved = False
        self._throw_prompted = False
        self._sensor_name = "SIMULATOR"
        self._displayed_max_m = 0.0
        self._render_height(0.0, instant_gauge=True)
        self._render_held_student_banner()

        # Pick a fun realistic throw near the target
        target_m = self.settings.target_height_ft / config.METERS_TO_FEET
        peak_m = max(0.45, target_m + random.uniform(-0.42, 0.38))
        steps = 22
        self._set_pill(self.measure_dot, self.measure_val, "Simulating...", self.theme["accent"])
        self._set_notice("Simulating ball throw upward flight...", self.theme["sky"])

        def step(i: int) -> None:
            if not self._sim_running:
                return
            if i <= steps:
                # Ease-out parabolic rise
                frac = i / steps
                cur_m = peak_m * (1.0 - (1.0 - frac) ** 2)
                self._displayed_max_m = max(self._displayed_max_m, cur_m)
                self._render_height(self._displayed_max_m)
                self._sim_job = self.after(35, lambda: step(i + 1))
            else:
                self._finish_simulation()

        step(1)

    def _finish_simulation(self) -> None:
        self._cancel_simulation()
        self._set_pill(self.measure_dot, self.measure_val, "Throw Locked", self.theme["warn"])
        self._render_held_student_banner()
        self._update_controls()
        if self._mode == "test":
            self._set_notice(
                f"Test throw finished ({self._displayed_max_m * config.METERS_TO_FEET:.2f} ft) — NOT recorded.",
                self.theme["warn"],
            )
        else:
            self._set_notice(
                "Simulated throw locked! Enter student name to record to sheet.",
                self.theme["accent"],
            )
            if self.settings.auto_prompt_save:
                self._throw_prompted = True
                self.after(260, self._open_save_dialog)

    def _cancel_simulation(self) -> None:
        self._sim_running = False
        if self._sim_job is not None:
            try:
                self.after_cancel(self._sim_job)
            except ValueError:
                pass
            self._sim_job = None

    # ========================================================================
    #  LEADERBOARD & SHEET OPERATIONS
    # ========================================================================
    def _on_search_change(self, _event=None) -> None:
        self._search_text = self.search_entry.get().strip().lower()
        self._refresh_leaderboard()

    def _on_view_mode_change(self, value: str) -> None:
        self._view_mode = "leaderboard" if "Leaderboard" in value else "all"
        self._style_view_buttons()
        self._refresh_leaderboard()

    def _on_sort_change(self, value: str) -> None:
        if "Highest" in value:
            self.settings.ranking_mode = "highest"
        elif "Latest" in value:
            self.settings.ranking_mode = "latest"
        else:
            self.settings.ranking_mode = "closest"
        save_settings(self.settings)
        self.store.sync(
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
        )
        self._apply_mode_styling()
        self._refresh_leaderboard()

    def _refresh_leaderboard(self) -> None:
        t = self.theme
        target_ft = self.settings.target_height_ft
        tol_ft = self.settings.target_tolerance_ft
        rank_mode = self.settings.ranking_mode

        # 1. Update KPI summary cards
        lb_all = self.store.leaderboard_best(target_ft=target_ft, ranking_mode=rank_mode)
        total_students = len(lb_all)
        total_throws = len(self.store.records)
        self.kpi_count_val.configure(
            text=f"{total_students} Student{'s' if total_students != 1 else ''}"
        )
        self.kpi_count_sub.configure(
            text=f"{total_throws} official throw{'s' if total_throws != 1 else ''}"
        )

        if lb_all:
            leader_rec, _ = lb_all[0]
            leader_short = (
                leader_rec.student_name
                if len(leader_rec.student_name) <= 15
                else leader_rec.student_name[:14] + "…"
            )
            self.kpi_leader_val.configure(text=leader_short, text_color=t["gold"])
            self.kpi_leader_sub.configure(
                text=f"{leader_rec.height_ft:.2f} ft  ·  {leader_rec.height_cm:.1f} cm"
            )
        else:
            self.kpi_leader_val.configure(text="—", text_color=t["text_primary"])
            self.kpi_leader_sub.configure(text="Waiting for first throw")

        if rank_mode == "highest":
            self.kpi_goal_val.configure(text="Highest Throw", text_color=t["sky"])
            self.kpi_goal_sub.configure(text=f"Ref line: {target_ft:.2f} ft (click to edit)")
        else:
            self.kpi_goal_val.configure(text=f"{target_ft:.2f} ft Target", text_color=t["accent"])
            self.kpi_goal_sub.configure(text=f"Bullseye ±{tol_ft:.2f} ft (click to edit)")

        # 2. Sync status footer
        if self.store.last_sync_error:
            self.sync_label.configure(text=f"Note: {self.store.last_sync_error}", text_color=t["warn"])
        else:
            self.sync_label.configure(
                text=f"Auto-saved: data/{self.store.xlsx_path.name} & .csv",
                text_color=t["accent"],
            )

        # 3. Rebuild visible rows
        for child in self.list_scroll.winfo_children():
            child.destroy()

        query = self._search_text
        rows_to_render: list[tuple[int, ThrowRecord, Optional[int]]] = []

        if self._view_mode == "leaderboard":
            for rank, (rec, attempts) in enumerate(lb_all, start=1):
                if query and query not in rec.student_name.lower() and query not in rec.class_section.lower():
                    continue
                rows_to_render.append((rank, rec, attempts))
        else:
            ranked_all = self.store.rank_records(
                self.store.records, target_ft=target_ft, ranking_mode=rank_mode
            )
            for idx, rec in enumerate(ranked_all, start=1):
                if query and query not in rec.student_name.lower() and query not in rec.class_section.lower():
                    continue
                rows_to_render.append((idx, rec, None))

        if not rows_to_render:
            empty = ctk.CTkFrame(self.list_scroll, fg_color="transparent")
            empty.grid(row=0, column=0, sticky="ew", pady=48)
            msg = (
                "No matching students found."
                if query
                else "No official student throws recorded yet."
            )
            sub = (
                "Try clearing your search filter."
                if query
                else "In Competition Mode, press Start Throw, toss the ball,\nand enter the student's name to record their height."
            )
            ctk.CTkLabel(
                empty,
                text=msg,
                font=ctk.CTkFont(family="Segoe UI", size=14, weight="bold"),
                text_color=t["text_secondary"],
            ).pack()
            ctk.CTkLabel(
                empty,
                text=sub,
                font=ctk.CTkFont(family="Segoe UI", size=12),
                text_color=t["text_muted"],
                justify="center",
            ).pack(pady=(6, 0))
            return

        for row_idx, (rank, rec, total_attempts) in enumerate(rows_to_render):
            self._render_student_row(row_idx, rank, rec, total_attempts)

    def _render_student_row(
        self,
        row_idx: int,
        rank: int,
        rec: ThrowRecord,
        total_attempts: Optional[int],
    ) -> None:
        t = self.theme
        target_ft = self.settings.target_height_ft
        tol_ft = self.settings.target_tolerance_ft
        diff_ft = rec.height_ft - target_ft

        is_leader_view = self._view_mode == "leaderboard" and self.settings.ranking_mode != "latest"
        is_podium = is_leader_view and rank in (1, 2, 3)

        bg_color = t["bg_row"] if row_idx % 2 == 0 else t["bg_row_alt"]
        border_col = t["gold"] if (is_podium and rank == 1) else t["border"]

        row_card = ctk.CTkFrame(
            self.list_scroll,
            fg_color=bg_color,
            corner_radius=10,
            border_width=1,
            border_color=border_col,
            cursor="hand2",
        )
        row_card.grid(row=row_idx, column=0, sticky="ew", pady=3, padx=2)
        row_card.grid_columnconfigure(0, minsize=40)
        row_card.grid_columnconfigure(1, weight=1)
        row_card.grid_columnconfigure(2, minsize=82)
        row_card.grid_columnconfigure(3, minsize=90)
        row_card.grid_columnconfigure(4, minsize=76)
        row_card.grid_columnconfigure(5, minsize=34)

        # Rank Badge
        if is_podium:
            medal_colors = {1: t["gold"], 2: t["silver"], 3: t["bronze"]}
            rank_text = f"#{rank}"
            rank_bg = medal_colors[rank]
            rank_fg = "#0F172A" if self.settings.theme_mode == "dark" else "#FFFFFF"
        else:
            rank_text = f"{rank}"
            rank_bg = t["bg_well"]
            rank_fg = t["text_muted"]

        rank_lbl = ctk.CTkLabel(
            row_card,
            text=rank_text,
            width=30,
            height=26,
            corner_radius=7,
            fg_color=rank_bg,
            text_color=rank_fg,
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
        )
        rank_lbl.grid(row=0, column=0, padx=(8, 4), pady=8)

        # Student Name + Meta
        info = ctk.CTkFrame(row_card, fg_color="transparent")
        info.grid(row=0, column=1, sticky="ew", padx=4, pady=6)

        name_lbl = ctk.CTkLabel(
            info,
            text=rec.student_name,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            text_color=t["text_primary"],
            anchor="w",
        )
        name_lbl.pack(anchor="w")

        meta_bits = []
        if rec.class_section:
            meta_bits.append(rec.class_section)
        if total_attempts is not None:
            meta_bits.append(f"Best of {total_attempts}" if total_attempts > 1 else "1 throw")
        else:
            meta_bits.append(f"Attempt #{rec.attempt}")
            if len(rec.timestamp) >= 16:
                meta_bits.append(rec.timestamp[11:16])

        meta_lbl = ctk.CTkLabel(
            info,
            text="  ·  ".join(meta_bits),
            font=ctk.CTkFont(family="Segoe UI", size=10),
            text_color=t["text_muted"],
            anchor="w",
        )
        meta_lbl.pack(anchor="w")

        # Feet
        ft_lbl = ctk.CTkLabel(
            row_card,
            text=f"{rec.height_ft:.2f} ft",
            font=ctk.CTkFont(family="Consolas", size=14, weight="bold"),
            text_color=t["text_primary"],
            anchor="e",
        )
        ft_lbl.grid(row=0, column=2, sticky="e", padx=6)

        # Centimeters
        cm_lbl = ctk.CTkLabel(
            row_card,
            text=f"{rec.height_cm:.1f} cm",
            font=ctk.CTkFont(family="Consolas", size=13, weight="bold"),
            text_color=t["sky"],
            anchor="e",
        )
        cm_lbl.grid(row=0, column=3, sticky="e", padx=6)

        # Target Diff Pill
        if self.settings.ranking_mode == "highest":
            diff_text = f"{rec.height_m:.2f}m"
            diff_color = t["text_muted"]
        elif abs(diff_ft) <= tol_ft:
            diff_text = f"{diff_ft:+.2f} ✓"
            diff_color = t["accent"]
        elif diff_ft < 0:
            diff_text = f"{diff_ft:+.2f} ft"
            diff_color = t["text_secondary"]
        else:
            diff_text = f"{diff_ft:+.2f} ft"
            diff_color = t["warn"]

        diff_lbl = ctk.CTkLabel(
            row_card,
            text=diff_text,
            font=ctk.CTkFont(family="Consolas", size=11, weight="bold"),
            text_color=diff_color,
            anchor="e",
        )
        diff_lbl.grid(row=0, column=4, sticky="e", padx=6)

        # Delete button
        del_btn = ctk.CTkButton(
            row_card,
            text="✕",
            width=26,
            height=26,
            corner_radius=7,
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            fg_color="transparent",
            hover_color=t["danger_soft"],
            text_color=t["text_dim"],
            command=lambda r=rec: self._on_delete_record(r),
        )
        del_btn.grid(row=0, column=5, padx=(2, 6))

        # Click row to spotlight student on the main stage card
        for widget in (row_card, rank_lbl, info, name_lbl, meta_lbl, ft_lbl, cm_lbl, diff_lbl):
            widget.bind("<Button-1>", lambda _e, r=rec: self._spotlight_student(r))

    def _spotlight_student(self, rec: ThrowRecord) -> None:
        """Display a recorded student's name and throw height on the main stage card."""
        if self._measure_state in ("MEASURING", "INITIALIZING") or self._sim_running:
            return
        if self._mode == "test":
            self._mode = "competition"
        self._held_record = rec
        self._current_throw_saved = True
        self._displayed_max_m = rec.height_m
        self._apply_mode_styling()
        self._render_height(rec.height_m)
        self._set_notice(
            f"Spotlighting {rec.student_name} — {rec.height_ft:.2f} ft ({rec.height_cm:.1f} cm).",
            self.theme["sky"],
        )

    def _on_delete_record(self, rec: ThrowRecord) -> None:
        confirmed = messagebox.askyesno(
            "Delete Throw Record",
            f"Remove throw by {rec.student_name} ({rec.height_ft:.2f} ft / {rec.height_cm:.1f} cm)?",
            parent=self,
        )
        if not confirmed:
            return
        self.store.delete_record(
            rec.record_id,
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
        )
        if self._held_record and self._held_record.record_id == rec.record_id:
            self._held_record = None
            self._render_held_student_banner()
        self._refresh_leaderboard()

    def _open_excel_sheet(self) -> None:
        # Ensure latest sheet exists on disk even if empty
        self.store.sync(
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
        )
        target = self.store.xlsx_path if self.store.xlsx_path.exists() else self.store.csv_path
        if not target.exists():
            messagebox.showinfo("No Sheet Yet", "Record at least one throw to generate the sheet.", parent=self)
            return
        try:
            os.startfile(str(target))  # type: ignore[attr-defined]
        except OSError as exc:
            messagebox.showerror("Could Not Open Sheet", f"Unable to open {target}:\n{exc}", parent=self)

    def _export_copy(self) -> None:
        default_name = f"five_foot_throw_results_{time.strftime('%Y%m%d_%H%M')}.xlsx"
        chosen = filedialog.asksaveasfilename(
            parent=self,
            title="Export Competition Sheet",
            initialfile=default_name,
            defaultextension=".xlsx",
            filetypes=[
                ("Excel Workbook (*.xlsx)", "*.xlsx"),
                ("CSV Spreadsheet (*.csv)", "*.csv"),
            ],
        )
        if not chosen:
            return
        dest = Path(chosen)
        try:
            if dest.suffix.lower() == ".csv":
                self.store.export_csv(dest)
            else:
                self.store.export_xlsx(
                    dest,
                    target_ft=self.settings.target_height_ft,
                    ranking_mode=self.settings.ranking_mode,
                )
            self._set_notice(f"Exported sheet successfully to {dest.name}", self.theme["accent"])
        except OSError as exc:
            messagebox.showerror("Export Failed", f"Could not write file:\n{exc}", parent=self)

    def _on_new_session(self) -> None:
        if not self.store.records:
            self._set_notice("Current session is already empty.", self.theme["text_muted"])
            return
        confirmed = messagebox.askyesno(
            "Start New Competition Session",
            f"Clear all {len(self.store.records)} throws from the current board?\n\n"
            "A backup copy of the current Excel & CSV sheets will be saved automatically in data/archives/.",
            parent=self,
        )
        if not confirmed:
            return
        archived = self.store.clear_session(
            target_ft=self.settings.target_height_ft,
            ranking_mode=self.settings.ranking_mode,
            archive=True,
        )
        self._held_record = None
        self._current_throw_saved = False
        self._displayed_max_m = 0.0
        self._render_height(0.0, instant_gauge=True)
        self._render_held_student_banner()
        self._refresh_leaderboard()
        note = (
            f"New session started! Previous sheet archived to archives/{archived.name}"
            if archived
            else "New session started!"
        )
        self._set_notice(note, self.theme["accent"])

    # ========================================================================
    #  TELEMETRY POLLING & THROW COMPLETION DETECTION
    # ========================================================================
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
            if ev.status != "CONNECTED":
                self._sensor_ok = False
            self._sync_connection_pills()
            if ev.status == "CONNECTED":
                self._set_notice(ev.message, self.theme["accent"])
            elif ev.status == "RECONNECTING":
                self._set_notice(ev.message, self.theme["warn"])
            else:
                self._set_notice(ev.message, self.theme["sky"])
            self._update_controls()

        elif ev.kind == "telemetry" and ev.telemetry is not None:
            self._apply_telemetry(ev.telemetry)

        elif ev.kind == "ack":
            if not ev.ok:
                self._set_notice(f"ESP32 rejected {ev.cmd}: {ev.message}", self.theme["danger"])
            elif ev.message:
                self._set_notice(ev.message, self.theme["sky"])

    def _sync_connection_pills(self) -> None:
        t = self.theme
        if self._conn_state == "CONNECTED":
            self._set_pill(self.conn_dot, self.conn_val, "Connected", t["accent"])
            self.connect_btn.configure(
                text="Disconnect",
                fg_color=t["neutral_btn"],
                hover_color=t["danger_hover"],
                text_color=t["text_primary"],
            )
        elif self._conn_state == "CONNECTING":
            self._set_pill(self.conn_dot, self.conn_val, "Connecting...", t["warn"])
            self.connect_btn.configure(
                text="Cancel",
                fg_color=t["neutral_btn"],
                hover_color=t["neutral_btn_hover"],
                text_color=t["text_primary"],
            )
        elif self._conn_state == "RECONNECTING":
            self._set_pill(self.conn_dot, self.conn_val, "Reconnecting...", t["warn"])
            self.connect_btn.configure(
                text="Disconnect",
                fg_color=t["neutral_btn"],
                hover_color=t["danger_hover"],
                text_color=t["text_primary"],
            )
        else:
            self._set_pill(self.conn_dot, self.conn_val, "Disconnected", t["text_dim"])
            self._set_pill(self.sensor_dot, self.sensor_val, "Waiting...", t["text_dim"])
            self.connect_btn.configure(
                text="Connect",
                fg_color=t["brand"],
                hover_color=t["brand_hover"],
                text_color="#FFFFFF",
            )

    def _apply_telemetry(self, tel: TelemetryData) -> None:
        t = self.theme
        prev_state = self._measure_state
        self._prev_measure_state = prev_state
        self._measure_state = tel.state
        self._sensor_ok = tel.sensor_ok
        self._sensor_name = tel.sensor or "IMU"
        self._sample_hz = tel.sample_hz
        self._valid_reading = tel.valid

        # Sensor badge
        if not tel.sensor_ok:
            self._set_pill(self.sensor_dot, self.sensor_val, "I2C Error", t["danger"])
        elif tel.state == "CALIBRATING":
            self._set_pill(self.sensor_dot, self.sensor_val, "Calibrating...", t["warn"])
        elif not tel.valid:
            bad_label = "Saturated" if "saturated" in tel.warning.lower() else "Invalid Reading"
            self._set_pill(self.sensor_dot, self.sensor_val, bad_label, t["danger"])
        else:
            hz_str = f"{tel.sensor} · {tel.sample_hz:.0f} Hz" if tel.sample_hz > 1 else f"{tel.sensor} OK"
            self._set_pill(self.sensor_dot, self.sensor_val, hz_str, t["accent"])

        # Measurement state badge
        state_map = {
            "CALIBRATING": ("Boot Calibrating", t["warn"]),
            "IDLE": ("Ready", t["text_dim"]),
            "INITIALIZING": ("Zeroing Ref...", t["sky"]),
            "MEASURING": ("Live Tracking", t["accent"] if self._mode == "competition" else t["warn"]),
            "STOPPED": ("Throw Locked", t["warn"]),
            "ERROR": ("Sensor Error", t["danger"]),
        }
        s_label, s_color = state_map.get(tel.state, (tel.state, t["text_dim"]))
        self._set_pill(self.measure_dot, self.measure_val, s_label, s_color)

        # Height tracking (preserve held student spotlight when ESP32 is IDLE)
        height_m = max(0.0, tel.max_height_m)
        if tel.state == "MEASURING":
            self._displayed_max_m = max(self._displayed_max_m, height_m)
            if not tel.stationary or self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M:
                self._saw_motion_in_run = True
            self._render_height(self._displayed_max_m)
        elif tel.state == "INITIALIZING":
            self._displayed_max_m = 0.0
            self._render_height(0.0, instant_gauge=True)
        elif tel.state == "STOPPED":
            self._displayed_max_m = max(self._displayed_max_m, height_m)
            self._render_height(self._displayed_max_m)
            self._render_held_student_banner()
        elif tel.state == "IDLE":
            # Only clear height if we're NOT currently spotlighting a saved student
            if self._held_record is None:
                self._displayed_max_m = height_m
                self._render_height(self._displayed_max_m)

        # Automatic post-throw save prompt (ONLY in Competition Mode!)
        if self._mode == "competition" and not self._current_throw_saved and not self._throw_prompted:
            # Case A: Firmware auto catch-lock (BMI160 transitions MEASURING -> STOPPED)
            if (
                prev_state == "MEASURING"
                and tel.state == "STOPPED"
                and self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M
                and self.settings.auto_prompt_save
            ):
                self._throw_prompted = True
                self.after(320, self._open_save_dialog)

            # Case B: Sensor stays in MEASURING after throw settles stationary (MPU6050)
            elif (
                tel.state == "MEASURING"
                and self._saw_motion_in_run
                and self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M
                and tel.stationary
                and self.settings.auto_prompt_save
            ):
                now = time.monotonic()
                if self._settle_start_ts is None:
                    self._settle_start_ts = now
                elif now - self._settle_start_ts >= config.AUTO_SETTLE_PROMPT_DELAY_S:
                    self._throw_prompted = True
                    self.client.send_stop()
                    self.after(220, self._open_save_dialog)
            else:
                self._settle_start_ts = None

        # Contextual notice bar
        if tel.warning:
            self._set_notice(f"Warning: {tel.warning}", t["danger"] if not tel.valid else t["warn"])
        elif tel.state == "CALIBRATING":
            self._set_notice("ESP32 boot calibration in progress — keep sensor completely still.", t["warn"])
        elif tel.state == "INITIALIZING":
            self._set_notice("Capturing zero-height reference — hold ball still for a moment...", t["sky"])
        elif tel.state == "MEASURING":
            motion = "Still (ready for toss)" if tel.stationary else "Motion detected — tracking peak!"
            tag = "TEST SENSING" if self._mode == "test" else "LIVE TRACKING"
            self._set_notice(f"{tag}  ·  {motion}", t["warn"] if self._mode == "test" else t["accent"])
        elif tel.state == "STOPPED":
            if self._mode == "test":
                self._set_notice("Test throw complete (not recorded). Press Start Test or Reset.", t["warn"])
            elif self._current_throw_saved and self._held_record:
                self._set_notice(
                    f"Saved {self._held_record.student_name}. Press Start Throw for the next student.",
                    t["accent"],
                )
            else:
                self._set_notice(
                    "Throw peak locked! Click 'Save Student Throw' (S) to record or Reset to discard.",
                    t["sky"],
                )
        elif tel.state == "IDLE" and self._held_record is None:
            self._set_notice(
                "Connected & ready. Hold ball still at launch position and press Start.",
                t["text_muted"],
            )

        self._update_controls()

    # ========================================================================
    #  HEIGHT RENDERING & BUTTON STATES
    # ========================================================================
    def _render_height(self, meters: float, instant_gauge: bool = False) -> None:
        t = self.theme
        feet = meters * config.METERS_TO_FEET
        cm = meters * config.METERS_TO_CM
        target_ft = self.settings.target_height_ft
        tol_ft = self.settings.target_tolerance_ft

        render_key = (
            self._mode,
            self.settings.ranking_mode,
            self.settings.theme_mode,
            f"{feet:.2f}",
            f"{cm:.1f}",
            f"{meters:.3f}",
            f"{target_ft:.2f}",
            f"{tol_ft:.2f}",
            instant_gauge,
        )
        if not instant_gauge and self._ui_cache.get("height_render") == render_key:
            return
        self._ui_cache["height_render"] = render_key

        self.feet_value_label.configure(text=f"{feet:.2f}")
        self.cm_label.configure(text=f"{cm:.1f} cm")
        self.meters_label.configure(text=f"{meters:.3f} m")
        self.gauge.set_height_ft(feet, instant=instant_gauge)

        # Dynamic color coding on Hero Number & Target Feedback Pill
        if self._mode == "test":
            self.feet_value_label.configure(text_color=t["warn"] if meters > 0.05 else t["text_primary"])
            self.target_feedback_pill.configure(
                text=f"  Test Reading: {feet:.2f} ft ({cm:.1f} cm)  ·  Not Recorded  ",
                fg_color=t["warn_soft"],
                text_color=t["warn"] if self.settings.theme_mode == "dark" else t["text_primary"],
            )
            return

        if meters < 0.02:
            self.feet_value_label.configure(text_color=t["text_primary"])
            goal_str = (
                "Mode: Highest Throw  ·  Ready"
                if self.settings.ranking_mode == "highest"
                else f"Goal: {target_ft:.2f} ft  ({target_ft * 30.48:.1f} cm)  ·  Ready"
            )
            self.target_feedback_pill.configure(
                text=f"  {goal_str}  ",
                fg_color=t["bg_subcard"],
                text_color=t["text_muted"],
            )
            return

        if self.settings.ranking_mode == "highest":
            self.feet_value_label.configure(text_color=t["sky"])
            self.target_feedback_pill.configure(
                text=f"  Peak Height: {feet:.2f} ft  ({cm:.1f} cm)  ",
                fg_color=t["sky_soft"],
                text_color=t["sky"],
            )
            return

        diff_ft = feet - target_ft
        if abs(diff_ft) <= tol_ft:
            self.feet_value_label.configure(text_color=t["accent"])
            self.target_feedback_pill.configure(
                text=f"  ON TARGET!  {diff_ft:+.2f} ft from {target_ft:.2f} ft goal  ",
                fg_color=t["accent_soft"],
                text_color=t["accent"] if self.settings.theme_mode == "dark" else t["text_primary"],
            )
        elif diff_ft < 0:
            self.feet_value_label.configure(text_color=t["sky"])
            self.target_feedback_pill.configure(
                text=f"  {abs(diff_ft):.2f} ft short of {target_ft:.2f} ft goal  ",
                fg_color=t["sky_soft"],
                text_color=t["sky"],
            )
        else:
            self.feet_value_label.configure(text_color=t["warn"])
            self.target_feedback_pill.configure(
                text=f"  +{diff_ft:.2f} ft over {target_ft:.2f} ft goal  ",
                fg_color=t["warn_soft"],
                text_color=t["warn"] if self.settings.theme_mode == "dark" else t["text_primary"],
            )

    def _set_pill(self, dot: ctk.CTkLabel, label: ctk.CTkLabel, text: str, color: str) -> None:
        cache_key = f"pill_{id(label)}"
        val = (text, color)
        if self._ui_cache.get(cache_key) == val:
            return
        self._ui_cache[cache_key] = val
        dot.configure(text_color=color)
        label.configure(text=text)

    def _set_notice(self, text: str, color: str) -> None:
        val = (text, color)
        if self._ui_cache.get("notice") == val:
            return
        self._ui_cache["notice"] = val
        self.notice_label.configure(text=text, text_color=color)

    def _update_controls(self) -> None:
        t = self.theme
        connected = self._conn_state == "CONNECTED"
        active_conn = self._conn_state in ("CONNECTING", "CONNECTED", "RECONNECTING")

        ip_state = "disabled" if active_conn else "normal"
        if self._ui_cache.get("ip_state") != ip_state:
            self._ui_cache["ip_state"] = ip_state
            self.ip_entry.configure(state=ip_state)

        can_start = connected and self._sensor_ok and self._measure_state != "CALIBRATING"
        can_stop = (connected and self._measure_state in ("MEASURING", "INITIALIZING")) or self._sim_running
        can_save = (
            self._mode == "competition"
            and self._displayed_max_m >= config.MIN_RECORDABLE_HEIGHT_M
            and not self._sim_running
            and self._measure_state not in ("INITIALIZING",)
        )

        # Only reconfigure a button when its state/style/label actually changes
        # (prevents 20 Hz telemetry from redrawing buttons and causing visual vibration)
        start_bg = t["warn"] if self._mode == "test" else t["accent"]
        start_hov = t["warn_hover"] if self._mode == "test" else t["accent_hover"]
        start_text = "Start Test" if self._mode == "test" else "Start Throw"
        start_spec = (
            "normal" if can_start else "disabled",
            start_bg if can_start else t["neutral_btn"],
            start_hov,
            "#FFFFFF" if can_start else t["text_dim"],
            t["text_dim"],
            start_text,
        )
        if self._ui_cache.get("start_btn") != start_spec:
            self._ui_cache["start_btn"] = start_spec
            self.start_btn.configure(
                state=start_spec[0],
                fg_color=start_spec[1],
                hover_color=start_spec[2],
                text_color=start_spec[3],
                text_color_disabled=start_spec[4],
                text=start_spec[5],
            )

        stop_spec = (
            "normal" if can_stop else "disabled",
            t["danger"] if can_stop else t["neutral_btn"],
            t["danger_hover"],
            "#FFFFFF" if can_stop else t["text_dim"],
            t["text_dim"],
        )
        if self._ui_cache.get("stop_btn") != stop_spec:
            self._ui_cache["stop_btn"] = stop_spec
            self.stop_btn.configure(
                state=stop_spec[0],
                fg_color=stop_spec[1],
                hover_color=stop_spec[2],
                text_color=stop_spec[3],
                text_color_disabled=stop_spec[4],
            )

        if self._mode == "test":
            save_text = "Test Mode (No Save)"
        elif self._current_throw_saved and self._held_record is not None:
            save_text = "Save Another Copy"
        else:
            save_text = "Save Student Throw"

        save_spec = (
            "normal" if can_save else "disabled",
            t["brand"] if can_save else t["neutral_btn"],
            t["brand_hover"],
            "#FFFFFF" if can_save else t["text_dim"],
            t["text_dim"],
            save_text,
        )
        if self._ui_cache.get("save_btn") != save_spec:
            self._ui_cache["save_btn"] = save_spec
            self.save_btn.configure(
                state=save_spec[0],
                fg_color=save_spec[1],
                hover_color=save_spec[2],
                text_color=save_spec[3],
                text_color_disabled=save_spec[4],
                text=save_spec[5],
            )

    # ========================================================================
    #  KEYBOARD SHORTCUTS & CLEANUP
    # ========================================================================
    def _is_typing(self) -> bool:
        focus = self.focus_get()
        if focus is None:
            return False
        if self._active_dialog is not None and self._active_dialog.winfo_exists():
            return True
        cls_name = focus.winfo_class().lower()
        return "entry" in cls_name or "text" in cls_name

    def _kb_space(self, _event=None) -> None:
        if self._is_typing():
            return
        if self._measure_state in ("MEASURING", "INITIALIZING") or self._sim_running:
            self._on_stop()
        elif self.client.is_connected and self._sensor_ok:
            self._on_start()

    def _kb_save(self, _event=None) -> None:
        if self._is_typing():
            return
        self._on_manual_save_click()

    def _kb_reset(self, _event=None) -> None:
        if self._is_typing():
            return
        self._on_reset()

    def _kb_toggle_test(self, _event=None) -> None:
        if self._is_typing():
            return
        target = "Test Sensing" if self._mode == "competition" else "Competition Mode"
        self._on_mode_changed(target)

    def _on_close(self) -> None:
        self._cancel_simulation()
        self.client.disconnect(silent=True)
        self.destroy()
