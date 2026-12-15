"""Custom high-craft UI widgets and dialogs for Five-Foot Throw Competition Suite."""

from __future__ import annotations

import tkinter as tk
from typing import Callable, Optional
import customtkinter as ctk

import config
from storage import CompetitionSettings


# ============================================================================
#  CURATED DUAL-THEME PALETTES (DARK ARENA + DAYLIGHT CLASSROOM)
# ============================================================================
THEMES: dict[str, dict[str, str]] = {
    "dark": {
        "bg_main": "#070B14",
        "bg_header": "#0B1120",
        "bg_card": "#0F172A",
        "bg_subcard": "#152036",
        "bg_well": "#090E1A",
        "bg_row": "#131D33",
        "bg_row_alt": "#0F172A",
        "bg_row_hover": "#1B2945",
        "border": "#1E293B",
        "border_strong": "#334155",
        "text_primary": "#F8FAFC",
        "text_secondary": "#CBD5E1",
        "text_muted": "#94A3B8",
        "text_dim": "#64748B",
        # Semantic accents
        "accent": "#10B981",          # Competition Emerald
        "accent_hover": "#059669",
        "accent_soft": "#064E3B",
        "brand": "#6366F1",           # Indigo brand
        "brand_hover": "#4F46E5",
        "sky": "#38BDF8",             # Cyan metric highlight
        "sky_soft": "#0C2D48",
        "warn": "#F59E0B",            # Test Mode / Amber
        "warn_hover": "#D97706",
        "warn_soft": "#3B2506",
        "danger": "#EF4444",
        "danger_hover": "#DC2626",
        "danger_soft": "#3F1219",
        "neutral_btn": "#1E293B",
        "neutral_btn_hover": "#334155",
        # Podium & Gauge
        "gold": "#FBBF24",
        "silver": "#CBD5E1",
        "bronze": "#FB923C",
        "gauge_track": "#0A101E",
        "gauge_grid": "#1E293B",
        "gauge_zone": "#083A2F",
    },
    "light": {
        "bg_main": "#F1F5F9",
        "bg_header": "#FFFFFF",
        "bg_card": "#FFFFFF",
        "bg_subcard": "#F8FAFC",
        "bg_well": "#EEF2F7",
        "bg_row": "#F8FAFC",
        "bg_row_alt": "#FFFFFF",
        "bg_row_hover": "#EEF2FF",
        "border": "#E2E8F0",
        "border_strong": "#CBD5E1",
        "text_primary": "#0F172A",
        "text_secondary": "#334155",
        "text_muted": "#64748B",
        "text_dim": "#94A3B8",
        # Semantic accents
        "accent": "#059669",
        "accent_hover": "#047857",
        "accent_soft": "#D1FAE5",
        "brand": "#4F46E5",
        "brand_hover": "#4338CA",
        "sky": "#0284C7",
        "sky_soft": "#E0F2FE",
        "warn": "#D97706",
        "warn_hover": "#B45309",
        "warn_soft": "#FEF3C7",
        "danger": "#DC2626",
        "danger_hover": "#B91C1C",
        "danger_soft": "#FEE2E2",
        "neutral_btn": "#E2E8F0",
        "neutral_btn_hover": "#CBD5E1",
        # Podium & Gauge
        "gold": "#D97706",
        "silver": "#64748B",
        "bronze": "#C2410C",
        "gauge_track": "#E2E8F0",
        "gauge_grid": "#CBD5E1",
        "gauge_zone": "#D1FAE5",
    },
}


def _rounded_rect(
    canvas: tk.Canvas,
    x1: float,
    y1: float,
    x2: float,
    y2: float,
    radius: float,
    **kwargs,
) -> int:
    """Draw a crisp rounded rectangle on a Tk canvas."""
    r = max(0.0, min(radius, (x2 - x1) / 2.0, (y2 - y1) / 2.0))
    if r <= 1.0:
        return canvas.create_rectangle(x1, y1, x2, y2, **kwargs)
    points = [
        x1 + r, y1,
        x2 - r, y1,
        x2, y1,
        x2, y1 + r,
        x2, y2 - r,
        x2, y2,
        x2 - r, y2,
        x1 + r, y2,
        x1, y2,
        x1, y2 - r,
        x1, y1 + r,
        x1, y1,
    ]
    return canvas.create_polygon(points, smooth=True, **kwargs)


class HeightTowerGauge(tk.Canvas):
    """Animated vertical height barometer with ft/cm ticks and glowing target line."""

    def __init__(
        self,
        master: tk.Misc,
        theme: dict[str, str],
        target_ft: float = config.TARGET_HEIGHT_FT,
        tolerance_ft: float = config.TARGET_TOLERANCE_FT,
        **kwargs,
    ) -> None:
        super().__init__(
            master,
            bg=theme["bg_card"],
            highlightthickness=0,
            bd=0,
            width=190,
            height=300,
            **kwargs,
        )
        self._theme = theme
        self._target_ft = target_ft
        self._tolerance_ft = tolerance_ft
        self._show_target = True
        self._test_mode = False
        self._target_value_ft = 0.0
        self._display_value_ft = 0.0
        self._anim_job: Optional[str] = None

        self.bind("<Configure>", lambda _e: self._redraw())

    def set_theme(self, theme: dict[str, str]) -> None:
        self._theme = theme
        self.configure(bg=theme["bg_card"])
        self._redraw()

    def set_config(
        self,
        target_ft: float,
        tolerance_ft: float,
        show_target: bool = True,
        test_mode: bool = False,
    ) -> None:
        self._target_ft = max(0.5, target_ft)
        self._tolerance_ft = max(0.02, tolerance_ft)
        self._show_target = show_target
        self._test_mode = test_mode
        self._redraw()

    def set_height_ft(self, feet: float, instant: bool = False) -> None:
        new_ft = max(0.0, float(feet))
        if (
            not instant
            and self._anim_job is None
            and abs(new_ft - self._target_value_ft) < 0.004
            and abs(new_ft - self._display_value_ft) < 0.004
        ):
            return
        self._target_value_ft = new_ft
        if instant:
            self._display_value_ft = self._target_value_ft
            if self._anim_job:
                self.after_cancel(self._anim_job)
                self._anim_job = None
            self._redraw()
            return
        if self._anim_job is None:
            self._animate()

    def _animate(self) -> None:
        diff = self._target_value_ft - self._display_value_ft
        if abs(diff) < 0.008:
            self._display_value_ft = self._target_value_ft
            self._anim_job = None
            self._redraw()
            return
        self._display_value_ft += diff * 0.28
        self._redraw()
        self._anim_job = self.after(18, self._animate)

    def _scale_max_ft(self) -> float:
        base = max(8.0, self._target_ft * 1.55)
        peak = max(self._display_value_ft, self._target_value_ft)
        if peak <= base - 0.5:
            return float(int(base + 0.999))
        return float(int(peak + 2.5))

    def _bar_color(self, val_ft: float) -> str:
        t = self._theme
        if self._test_mode:
            return t["warn"]
        if val_ft < 0.05:
            return t["border_strong"]
        if not self._show_target:
            return t["sky"]
        diff = val_ft - self._target_ft
        if abs(diff) <= self._tolerance_ft:
            return t["accent"]
        if diff > self._tolerance_ft:
            return t["warn"]
        return t["sky"]

    def _redraw(self) -> None:
        self.delete("all")
        w = max(160, self.winfo_width())
        h = max(220, self.winfo_height())
        t = self._theme

        pad_top = 24
        pad_bottom = 22
        track_w = 42
        track_x1 = (w - track_w) / 2 - 4
        track_x2 = track_x1 + track_w
        track_y1 = pad_top
        track_y2 = h - pad_bottom
        track_h = max(60.0, track_y2 - track_y1)

        max_ft = self._scale_max_ft()

        def ft_to_y(ft: float) -> float:
            ratio = max(0.0, min(1.0, ft / max_ft))
            return track_y2 - ratio * track_h

        # Top mini-header
        self.create_text(
            w / 2,
            10,
            text="ALTITUDE GAUGE",
            fill=t["text_dim"],
            font=("Segoe UI", 8, "bold"),
        )

        # Track outer shell
        _rounded_rect(
            self,
            track_x1,
            track_y1,
            track_x2,
            track_y2,
            radius=12,
            fill=t["gauge_track"],
            outline=t["border_strong"],
            width=1.5,
        )

        # Bullseye target band inside track
        if self._show_target and not self._test_mode:
            y_hi = ft_to_y(self._target_ft + self._tolerance_ft)
            y_lo = ft_to_y(max(0.0, self._target_ft - self._tolerance_ft))
            self.create_rectangle(
                track_x1 + 3,
                y_hi,
                track_x2 - 3,
                y_lo,
                fill=t["gauge_zone"],
                outline="",
            )

        # Horizontal scale ticks (ft on left, cm on right)
        step = 1 if max_ft <= 10 else 2
        for ft_tick in range(0, int(max_ft) + 1, step):
            y = ft_to_y(float(ft_tick))
            # Left tick
            self.create_line(track_x1 - 6, y, track_x1 - 1, y, fill=t["gauge_grid"], width=1)
            self.create_text(
                track_x1 - 10,
                y,
                text=f"{ft_tick}ft",
                anchor="e",
                fill=t["text_dim"],
                font=("Consolas", 8),
            )
            # Subtle interior tick
            if 0 < ft_tick < max_ft:
                self.create_line(
                    track_x1 + 4,
                    y,
                    track_x2 - 4,
                    y,
                    fill=t["gauge_grid"],
                    dash=(2, 3),
                )
            # Right cm label (every 2 ft to keep uncluttered)
            if ft_tick % (step * 2) == 0:
                cm_val = int(round(ft_tick * 30.48))
                self.create_text(
                    track_x2 + 10,
                    y,
                    text=f"{cm_val}cm",
                    anchor="w",
                    fill=t["text_dim"],
                    font=("Consolas", 8),
                )

        # Filled height bar
        val_ft = self._display_value_ft
        bar_color = self._bar_color(val_ft)
        if val_ft > 0.01:
            y_val = ft_to_y(val_ft)
            inner_pad = 4
            fill_top = min(y_val, track_y2 - 8)
            _rounded_rect(
                self,
                track_x1 + inner_pad,
                fill_top,
                track_x2 - inner_pad,
                track_y2 - inner_pad,
                radius=8,
                fill=bar_color,
                outline="",
            )
            # Glowing apex cap line
            self.create_line(
                track_x1 + 3,
                y_val,
                track_x2 - 3,
                y_val,
                fill=t["text_primary"],
                width=2,
            )

        # Target reference line + pill
        if self._show_target and not self._test_mode:
            y_tgt = ft_to_y(self._target_ft)
            self.create_line(
                track_x1 - 8,
                y_tgt,
                track_x2 + 8,
                y_tgt,
                fill=t["accent"],
                width=2,
                dash=(4, 2),
            )
            # Compact target tag on right
            tag_x1 = track_x2 + 6
            tag_x2 = min(w - 2, tag_x1 + 54)
            _rounded_rect(
                self,
                tag_x1,
                y_tgt - 9,
                tag_x2,
                y_tgt + 9,
                radius=5,
                fill=t["accent"],
                outline="",
            )
            self.create_text(
                (tag_x1 + tag_x2) / 2,
                y_tgt,
                text=f"{self._target_ft:.1f} ft",
                fill="#FFFFFF",
                font=("Segoe UI", 8, "bold"),
            )

        # Current peak callout at bottom
        cm_now = val_ft * 30.48
        self.create_text(
            w / 2,
            h - 8,
            text=f"{val_ft:.2f} ft  ·  {cm_now:.0f} cm",
            fill=bar_color if val_ft > 0.05 else t["text_dim"],
            font=("Consolas", 9, "bold"),
        )


class SaveThrowDialog(ctk.CTkToplevel):
    """Modal prompt shown after an official throw to record the student's height."""

    def __init__(
        self,
        master: ctk.CTk,
        theme: dict[str, str],
        height_m: float,
        target_ft: float,
        tolerance_ft: float,
        ranking_mode: str,
        recent_students: list[tuple[str, str]],
        is_new_leader: bool,
        on_save: Callable[[str, str, bool], None],
        initial_name: str = "",
        initial_class: str = "",
    ) -> None:
        super().__init__(master)
        self._theme = theme
        self._on_save = on_save
        self._submitted = False

        feet = height_m * config.METERS_TO_FEET
        cm = height_m * config.METERS_TO_CM
        diff_ft = feet - target_ft

        self.title("Record Student Throw")
        self.geometry("500x485")
        self.resizable(False, False)
        self.configure(fg_color=theme["bg_card"])
        self.transient(master)
        self.grab_set()

        # Center over parent window
        self.update_idletasks()
        px = master.winfo_rootx() + (master.winfo_width() - 500) // 2
        py = master.winfo_rooty() + (master.winfo_height() - 485) // 2
        self.geometry(f"500x485+{max(20, px)}+{max(20, py)}")
        self.lift()

        # Top Accent Strip
        strip_color = theme["accent"] if abs(diff_ft) <= tolerance_ft or is_new_leader else theme["brand"]
        ctk.CTkFrame(self, fg_color=strip_color, height=5, corner_radius=0).pack(fill="x")

        body = ctk.CTkFrame(self, fg_color="transparent")
        body.pack(fill="both", expand=True, padx=24, pady=18)

        # Header
        header_row = ctk.CTkFrame(body, fg_color="transparent")
        header_row.pack(fill="x")
        ctk.CTkLabel(
            header_row,
            text="SAVE OFFICIAL THROW",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=theme["text_muted"],
        ).pack(side="left")

        if is_new_leader:
            ctk.CTkLabel(
                header_row,
                text="  NEW #1 LEADER!  ",
                font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
                fg_color=theme["accent"],
                text_color="#FFFFFF",
                corner_radius=8,
            ).pack(side="right")

        # Captured Height Showcase Box
        result_box = ctk.CTkFrame(
            body,
            fg_color=theme["bg_subcard"],
            corner_radius=14,
            border_width=1,
            border_color=theme["border_strong"],
        )
        result_box.pack(fill="x", pady=(10, 14))
        result_box.grid_columnconfigure((0, 1), weight=1)

        ft_col = ctk.CTkFrame(result_box, fg_color="transparent")
        ft_col.grid(row=0, column=0, padx=16, pady=12, sticky="w")
        ctk.CTkLabel(
            ft_col,
            text="HEIGHT IN FEET",
            font=ctk.CTkFont(family="Segoe UI", size=10, weight="bold"),
            text_color=theme["text_muted"],
        ).pack(anchor="w")
        ctk.CTkLabel(
            ft_col,
            text=f"{feet:.2f} ft",
            font=ctk.CTkFont(family="Segoe UI", size=34, weight="bold"),
            text_color=theme["text_primary"],
        ).pack(anchor="w")

        cm_col = ctk.CTkFrame(result_box, fg_color="transparent")
        cm_col.grid(row=0, column=1, padx=16, pady=12, sticky="e")
        ctk.CTkLabel(
            cm_col,
            text="HEIGHT IN CENTIMETERS",
            font=ctk.CTkFont(family="Segoe UI", size=10, weight="bold"),
            text_color=theme["text_muted"],
        ).pack(anchor="e")
        ctk.CTkLabel(
            cm_col,
            text=f"{cm:.1f} cm",
            font=ctk.CTkFont(family="Consolas", size=28, weight="bold"),
            text_color=theme["sky"],
        ).pack(anchor="e")

        # Verdict bar inside result box
        if ranking_mode == "highest":
            verdict_text = f"Height captured: {feet:.2f} ft ({cm:.1f} cm / {height_m:.3f} m)"
            verdict_color = theme["sky"]
        elif abs(diff_ft) <= tolerance_ft:
            verdict_text = f"ON TARGET! Within ±{tolerance_ft:.2f} ft of {target_ft:.2f} ft ({diff_ft:+.2f} ft)"
            verdict_color = theme["accent"]
        elif diff_ft < 0:
            verdict_text = f"{abs(diff_ft):.2f} ft below the {target_ft:.2f} ft target"
            verdict_color = theme["sky"]
        else:
            verdict_text = f"+{diff_ft:.2f} ft above the {target_ft:.2f} ft target"
            verdict_color = theme["warn"]

        ctk.CTkLabel(
            result_box,
            text=verdict_text,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=verdict_color,
        ).grid(row=1, column=0, columnspan=2, pady=(0, 10))

        # Student Name Input
        ctk.CTkLabel(
            body,
            text="Student Name *",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=theme["text_primary"],
            anchor="w",
        ).pack(fill="x", pady=(2, 4))

        self.name_entry = ctk.CTkEntry(
            body,
            placeholder_text="Enter student's full name...",
            height=40,
            font=ctk.CTkFont(family="Segoe UI", size=14),
            fg_color=theme["bg_well"],
            border_color=theme["border_strong"],
            text_color=theme["text_primary"],
        )
        if initial_name:
            self.name_entry.insert(0, initial_name)
        self.name_entry.pack(fill="x")

        # Class / Section Input
        ctk.CTkLabel(
            body,
            text="Class / Section / Team (Optional)",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=theme["text_secondary"],
            anchor="w",
        ).pack(fill="x", pady=(10, 4))

        self.class_entry = ctk.CTkEntry(
            body,
            placeholder_text="e.g., Grade 8A, Team Blue...",
            height=36,
            font=ctk.CTkFont(family="Segoe UI", size=13),
            fg_color=theme["bg_well"],
            border_color=theme["border_strong"],
            text_color=theme["text_primary"],
        )
        if initial_class:
            self.class_entry.insert(0, initial_class)
        self.class_entry.pack(fill="x")

        # Quick-pick recent students (for fast 2nd/3rd attempts)
        if recent_students:
            qp_frame = ctk.CTkFrame(body, fg_color="transparent")
            qp_frame.pack(fill="x", pady=(10, 0))
            ctk.CTkLabel(
                qp_frame,
                text="Quick pick (repeat attempt):",
                font=ctk.CTkFont(family="Segoe UI", size=11),
                text_color=theme["text_muted"],
            ).pack(anchor="w", pady=(0, 4))

            chips = ctk.CTkFrame(qp_frame, fg_color="transparent")
            chips.pack(fill="x")
            for s_name, s_cls in recent_students[:4]:
                label = f"{s_name}" if not s_cls else f"{s_name} ({s_cls})"
                if len(label) > 18:
                    label = label[:17] + "…"
                ctk.CTkButton(
                    chips,
                    text=label,
                    height=26,
                    corner_radius=13,
                    font=ctk.CTkFont(family="Segoe UI", size=11),
                    fg_color=theme["neutral_btn"],
                    hover_color=theme["neutral_btn_hover"],
                    text_color=theme["text_primary"],
                    width=10,
                    command=lambda n=s_name, c=s_cls: self._fill_student(n, c),
                ).pack(side="left", padx=(0, 6))

        # Validation error message
        self.err_label = ctk.CTkLabel(
            body,
            text="",
            font=ctk.CTkFont(family="Segoe UI", size=12),
            text_color=theme["danger"],
        )
        self.err_label.pack(fill="x", pady=(6, 0))

        # Action Buttons
        btn_row = ctk.CTkFrame(body, fg_color="transparent")
        btn_row.pack(fill="x", side="bottom", pady=(6, 0))
        btn_row.grid_columnconfigure(0, weight=1)
        btn_row.grid_columnconfigure(1, weight=1)
        btn_row.grid_columnconfigure(2, weight=2)

        ctk.CTkButton(
            btn_row,
            text="Cancel",
            height=42,
            corner_radius=10,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color=theme["neutral_btn"],
            hover_color=theme["neutral_btn_hover"],
            text_color=theme["text_primary"],
            command=self.destroy,
        ).grid(row=0, column=0, sticky="ew", padx=(0, 6))

        ctk.CTkButton(
            btn_row,
            text="Save & Reset",
            height=42,
            corner_radius=10,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color=theme["brand"],
            hover_color=theme["brand_hover"],
            text_color="#FFFFFF",
            command=lambda: self._submit(reset_after=True),
        ).grid(row=0, column=1, sticky="ew", padx=6)

        ctk.CTkButton(
            btn_row,
            text="Save & Hold on Screen",
            height=42,
            corner_radius=10,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color=theme["accent"],
            hover_color=theme["accent_hover"],
            text_color="#FFFFFF",
            command=lambda: self._submit(reset_after=False),
        ).grid(row=0, column=2, sticky="ew", padx=(6, 0))

        self.bind("<Return>", lambda _e: self._submit(reset_after=False))
        self.bind("<Escape>", lambda _e: self.destroy())
        self.after(60, self.name_entry.focus_set)

    def _fill_student(self, name: str, cls: str) -> None:
        self.name_entry.delete(0, "end")
        self.name_entry.insert(0, name)
        self.class_entry.delete(0, "end")
        self.class_entry.insert(0, cls)
        self.err_label.configure(text="")
        self.name_entry.focus_set()

    def _submit(self, reset_after: bool) -> None:
        if self._submitted:
            return
        name = self.name_entry.get().strip()
        cls = self.class_entry.get().strip()
        if not name:
            self.err_label.configure(text="Please enter the student's name to save this throw.")
            self.name_entry.focus_set()
            return
        self._submitted = True
        self._on_save(name, cls, reset_after)
        self.destroy()


class SettingsDialog(ctk.CTkToplevel):
    """Competition configuration dialog (target height, scoring rule, demo throw)."""

    def __init__(
        self,
        master: ctk.CTk,
        theme: dict[str, str],
        settings: CompetitionSettings,
        on_apply: Callable[[CompetitionSettings], None],
        on_simulate_throw: Callable[[], None],
    ) -> None:
        super().__init__(master)
        self._theme = theme
        self._settings = settings
        self._on_apply = on_apply
        self._on_simulate_throw = on_simulate_throw

        self.title("Competition Settings")
        self.geometry("480x485")
        self.resizable(False, False)
        self.configure(fg_color=theme["bg_card"])
        self.transient(master)
        self.grab_set()

        self.update_idletasks()
        px = master.winfo_rootx() + (master.winfo_width() - 480) // 2
        py = master.winfo_rooty() + (master.winfo_height() - 485) // 2
        self.geometry(f"480x485+{max(20, px)}+{max(20, py)}")
        self.lift()

        ctk.CTkFrame(self, fg_color=theme["brand"], height=5, corner_radius=0).pack(fill="x")

        body = ctk.CTkFrame(self, fg_color="transparent")
        body.pack(fill="both", expand=True, padx=24, pady=18)

        ctk.CTkLabel(
            body,
            text="COMPETITION SETTINGS",
            font=ctk.CTkFont(family="Segoe UI", size=14, weight="bold"),
            text_color=theme["text_primary"],
            anchor="w",
        ).pack(fill="x", pady=(0, 12))

        # Target Height
        ctk.CTkLabel(
            body,
            text="Target Throw Height (Feet)",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=theme["text_secondary"],
            anchor="w",
        ).pack(fill="x")

        tgt_row = ctk.CTkFrame(body, fg_color="transparent")
        tgt_row.pack(fill="x", pady=(4, 6))

        self.target_entry = ctk.CTkEntry(
            tgt_row,
            width=110,
            height=36,
            font=ctk.CTkFont(family="Consolas", size=15, weight="bold"),
            fg_color=theme["bg_well"],
            border_color=theme["border_strong"],
            text_color=theme["text_primary"],
        )
        self.target_entry.insert(0, f"{settings.target_height_ft:.2f}")
        self.target_entry.pack(side="left", padx=(0, 10))

        for preset in (3.0, 5.0, 6.0, 8.0, 10.0):
            ctk.CTkButton(
                tgt_row,
                text=f"{preset:.0f} ft",
                width=46,
                height=30,
                corner_radius=8,
                font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
                fg_color=theme["neutral_btn"],
                hover_color=theme["neutral_btn_hover"],
                text_color=theme["text_primary"],
                command=lambda p=preset: self._set_target(p),
            ).pack(side="left", padx=2)

        # Tolerance
        ctk.CTkLabel(
            body,
            text="Bullseye / On-Target Tolerance (± Feet)",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=theme["text_secondary"],
            anchor="w",
        ).pack(fill="x", pady=(8, 4))

        self.tol_entry = ctk.CTkEntry(
            body,
            width=110,
            height=34,
            font=ctk.CTkFont(family="Consolas", size=14),
            fg_color=theme["bg_well"],
            border_color=theme["border_strong"],
            text_color=theme["text_primary"],
        )
        self.tol_entry.insert(0, f"{settings.target_tolerance_ft:.2f}")
        self.tol_entry.pack(anchor="w")

        # Ranking Rule
        ctk.CTkLabel(
            body,
            text="Leaderboard Ranking Mode",
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            text_color=theme["text_secondary"],
            anchor="w",
        ).pack(fill="x", pady=(12, 4))

        mode_labels = {
            "closest": "Closest to Target",
            "highest": "Highest Throw",
            "latest": "Latest First",
        }
        self._label_to_mode = {v: k for k, v in mode_labels.items()}
        self.rank_seg = ctk.CTkSegmentedButton(
            body,
            values=list(mode_labels.values()),
            height=36,
            font=ctk.CTkFont(family="Segoe UI", size=12, weight="bold"),
            selected_color=theme["brand"],
            selected_hover_color=theme["brand_hover"],
        )
        self.rank_seg.set(mode_labels.get(settings.ranking_mode, "Closest to Target"))
        self.rank_seg.pack(fill="x")

        # Auto-prompt toggle
        self.auto_prompt_var = ctk.BooleanVar(value=settings.auto_prompt_save)
        ctk.CTkSwitch(
            body,
            text="Automatically ask to save student after throw finishes",
            variable=self.auto_prompt_var,
            font=ctk.CTkFont(family="Segoe UI", size=12),
            text_color=theme["text_primary"],
            progress_color=theme["accent"],
        ).pack(anchor="w", pady=(16, 8))

        # Dry-run simulator card
        sim_card = ctk.CTkFrame(
            body,
            fg_color=theme["bg_subcard"],
            corner_radius=10,
            border_width=1,
            border_color=theme["border"],
        )
        sim_card.pack(fill="x", pady=(8, 6))
        ctk.CTkLabel(
            sim_card,
            text="Dry-Run Simulator (No ESP32 Required)",
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            text_color=theme["text_muted"],
        ).pack(anchor="w", padx=12, pady=(8, 2))
        sim_row = ctk.CTkFrame(sim_card, fg_color="transparent")
        sim_row.pack(fill="x", padx=12, pady=(0, 8))
        ctk.CTkLabel(
            sim_row,
            text="Simulate a live ball throw to preview the workflow.",
            font=ctk.CTkFont(family="Segoe UI", size=11),
            text_color=theme["text_secondary"],
        ).pack(side="left")
        ctk.CTkButton(
            sim_row,
            text="Simulate Throw",
            width=116,
            height=28,
            corner_radius=8,
            font=ctk.CTkFont(family="Segoe UI", size=11, weight="bold"),
            fg_color=theme["warn"],
            hover_color=theme["warn_hover"],
            text_color="#FFFFFF",
            command=self._run_sim,
        ).pack(side="right")

        self.err_label = ctk.CTkLabel(
            body,
            text="",
            font=ctk.CTkFont(family="Segoe UI", size=11),
            text_color=theme["danger"],
        )
        self.err_label.pack(fill="x")

        # Footer buttons
        footer = ctk.CTkFrame(body, fg_color="transparent")
        footer.pack(fill="x", side="bottom", pady=(6, 0))
        ctk.CTkButton(
            footer,
            text="Cancel",
            width=100,
            height=38,
            corner_radius=10,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color=theme["neutral_btn"],
            hover_color=theme["neutral_btn_hover"],
            text_color=theme["text_primary"],
            command=self.destroy,
        ).pack(side="left")

        ctk.CTkButton(
            footer,
            text="Apply Settings",
            width=150,
            height=38,
            corner_radius=10,
            font=ctk.CTkFont(family="Segoe UI", size=13, weight="bold"),
            fg_color=theme["accent"],
            hover_color=theme["accent_hover"],
            text_color="#FFFFFF",
            command=self._apply,
        ).pack(side="right")

    def _set_target(self, value: float) -> None:
        self.target_entry.delete(0, "end")
        self.target_entry.insert(0, f"{value:.2f}")

    def _run_sim(self) -> None:
        self.destroy()
        self._on_simulate_throw()

    def _apply(self) -> None:
        try:
            target_ft = float(self.target_entry.get().strip())
            tol_ft = float(self.tol_entry.get().strip())
            if target_ft < 0.5 or target_ft > 50.0:
                raise ValueError("Target height must be between 0.5 and 50 ft.")
            if tol_ft < 0.02 or tol_ft > 5.0:
                raise ValueError("Tolerance must be between 0.02 and 5.0 ft.")
        except ValueError as exc:
            self.err_label.configure(text=str(exc))
            return

        updated = CompetitionSettings(
            target_height_ft=round(target_ft, 2),
            target_tolerance_ft=round(tol_ft, 2),
            ranking_mode=self._label_to_mode.get(self.rank_seg.get(), "closest"),
            auto_prompt_save=bool(self.auto_prompt_var.get()),
            theme_mode=self._settings.theme_mode,
            last_ip=self._settings.last_ip,
        )
        self._on_apply(updated)
        self.destroy()
