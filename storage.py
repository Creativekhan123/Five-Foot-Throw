"""Competition record storage with automatic CSV and formatted Excel (.xlsx) export.

Writes genuine OpenXML .xlsx workbooks using only the Python standard library
(zipfile + xml.sax.saxutils) so PyInstaller builds stay lightweight and
dependency-free while opening natively in Microsoft Excel, LibreOffice, and
Google Sheets.
"""

from __future__ import annotations

import csv
from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path
import shutil
import uuid
from xml.sax.saxutils import escape as xml_escape
import zipfile

import config


@dataclass
class ThrowRecord:
    """One recorded official competition throw by a student."""

    record_id: str
    student_name: str
    class_section: str
    attempt: int
    height_m: float
    height_ft: float
    height_cm: float
    sensor: str
    timestamp: str

    @property
    def student_key(self) -> str:
        return f"{self.student_name.strip().lower()}|{self.class_section.strip().lower()}"


@dataclass
class CompetitionSettings:
    """User-adjustable competition settings persisted locally."""

    target_height_ft: float = config.TARGET_HEIGHT_FT
    target_tolerance_ft: float = config.TARGET_TOLERANCE_FT
    ranking_mode: str = "closest"  # "closest" | "highest" | "latest"
    auto_prompt_save: bool = True
    theme_mode: str = "dark"  # "dark" | "light"
    last_ip: str = config.DEFAULT_ESP32_IP


def load_settings(path: Path = config.SETTINGS_JSON_PATH) -> CompetitionSettings:
    defaults = CompetitionSettings()
    if not path.exists():
        return defaults
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
        return CompetitionSettings(
            target_height_ft=max(0.5, float(raw.get("target_height_ft", defaults.target_height_ft))),
            target_tolerance_ft=max(0.02, float(raw.get("target_tolerance_ft", defaults.target_tolerance_ft))),
            ranking_mode=str(raw.get("ranking_mode", defaults.ranking_mode))
            if raw.get("ranking_mode") in ("closest", "highest", "latest")
            else defaults.ranking_mode,
            auto_prompt_save=bool(raw.get("auto_prompt_save", defaults.auto_prompt_save)),
            theme_mode="light" if raw.get("theme_mode") == "light" else "dark",
            last_ip=str(raw.get("last_ip", defaults.last_ip)).strip() or defaults.last_ip,
        )
    except (OSError, ValueError, TypeError):
        return defaults


def save_settings(settings: CompetitionSettings, path: Path = config.SETTINGS_JSON_PATH) -> None:
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "target_height_ft": round(settings.target_height_ft, 2),
            "target_tolerance_ft": round(settings.target_tolerance_ft, 2),
            "ranking_mode": settings.ranking_mode,
            "auto_prompt_save": settings.auto_prompt_save,
            "theme_mode": settings.theme_mode,
            "last_ip": settings.last_ip,
        }
        path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    except OSError:
        pass


class CompetitionStore:
    """Manages official student throw records and syncs them to CSV & Excel (.xlsx)."""

    CSV_HEADERS = [
        "Record ID",
        "Student Name",
        "Class / Section",
        "Attempt",
        "Height (ft)",
        "Height (cm)",
        "Height (m)",
        "Sensor",
        "Timestamp",
    ]

    def __init__(
        self,
        csv_path: Path = config.RECORDS_CSV_PATH,
        xlsx_path: Path = config.RECORDS_XLSX_PATH,
    ) -> None:
        self.csv_path = csv_path
        self.xlsx_path = xlsx_path
        self.records: list[ThrowRecord] = []
        self.last_sync_error: str = ""
        self.load()

    def load(self) -> None:
        """Load existing records from CSV if present."""
        self.records.clear()
        if not self.csv_path.exists():
            return
        try:
            with self.csv_path.open("r", newline="", encoding="utf-8-sig") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    name = (row.get("Student Name") or "").strip()
                    if not name:
                        continue
                    try:
                        height_m = float(row.get("Height (m)") or 0.0)
                        height_ft = float(row.get("Height (ft)") or (height_m * config.METERS_TO_FEET))
                        height_cm = float(row.get("Height (cm)") or (height_m * config.METERS_TO_CM))
                        attempt = int(row.get("Attempt") or 1)
                    except ValueError:
                        continue
                    self.records.append(
                        ThrowRecord(
                            record_id=(row.get("Record ID") or uuid.uuid4().hex[:8]).strip(),
                            student_name=name,
                            class_section=(row.get("Class / Section") or "").strip(),
                            attempt=attempt,
                            height_m=height_m,
                            height_ft=height_ft,
                            height_cm=height_cm,
                            sensor=(row.get("Sensor") or "IMU").strip(),
                            timestamp=(row.get("Timestamp") or "").strip(),
                        )
                    )
        except OSError as exc:
            self.last_sync_error = f"Could not load CSV: {exc}"

    def add_record(
        self,
        student_name: str,
        class_section: str,
        height_m: float,
        sensor: str,
        target_ft: float,
        ranking_mode: str = "closest",
    ) -> ThrowRecord:
        """Append a new official student throw and immediately sync CSV & Excel."""
        clean_name = " ".join(student_name.strip().split())
        clean_class = " ".join(class_section.strip().split())
        key = f"{clean_name.lower()}|{clean_class.lower()}"
        attempt = sum(1 for r in self.records if r.student_key == key) + 1

        safe_m = max(0.0, float(height_m))
        rec = ThrowRecord(
            record_id=uuid.uuid4().hex[:8],
            student_name=clean_name,
            class_section=clean_class,
            attempt=attempt,
            height_m=round(safe_m, 4),
            height_ft=round(safe_m * config.METERS_TO_FEET, 2),
            height_cm=round(safe_m * config.METERS_TO_CM, 1),
            sensor=sensor or "IMU",
            timestamp=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        )
        self.records.append(rec)
        self.sync(target_ft=target_ft, ranking_mode=ranking_mode)
        return rec

    def delete_record(
        self,
        record_id: str,
        target_ft: float,
        ranking_mode: str = "closest",
    ) -> bool:
        """Delete a throw by ID, renumber that student's attempts, and resync."""
        target = next((r for r in self.records if r.record_id == record_id), None)
        if target is None:
            return False
        key = target.student_key
        self.records = [r for r in self.records if r.record_id != record_id]
        idx = 1
        for r in self.records:
            if r.student_key == key:
                r.attempt = idx
                idx += 1
        self.sync(target_ft=target_ft, ranking_mode=ranking_mode)
        return True

    def clear_session(
        self,
        target_ft: float,
        ranking_mode: str = "closest",
        archive: bool = True,
    ) -> Path | None:
        """Archive the existing Excel/CSV sheets and start a fresh competition session."""
        archived_path: Path | None = None
        if archive and self.records:
            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            archive_dir = self.csv_path.parent / "archives"
            archive_dir.mkdir(parents=True, exist_ok=True)
            if self.xlsx_path.exists():
                archived_path = archive_dir / f"competition_{stamp}.xlsx"
                shutil.copy2(self.xlsx_path, archived_path)
            if self.csv_path.exists():
                shutil.copy2(self.csv_path, archive_dir / f"competition_{stamp}.csv")

        self.records.clear()
        self.sync(target_ft=target_ft, ranking_mode=ranking_mode)
        return archived_path

    def unique_students(self) -> list[tuple[str, str]]:
        """Return unique (name, class_section) pairs in most-recently-seen order."""
        seen: set[str] = set()
        result: list[tuple[str, str]] = []
        for rec in reversed(self.records):
            if rec.student_key not in seen:
                seen.add(rec.student_key)
                result.append((rec.student_name, rec.class_section))
        return result

    def rank_records(
        self,
        records: list[ThrowRecord],
        target_ft: float,
        ranking_mode: str = "closest",
    ) -> list[ThrowRecord]:
        """Sort throws according to the selected competition rule."""
        if ranking_mode == "highest":
            return sorted(records, key=lambda r: (-r.height_m, r.timestamp))
        if ranking_mode == "latest":
            return list(reversed(records))
        # Default: closest to target height (tie-breaker: slightly higher or earlier)
        return sorted(
            records,
            key=lambda r: (abs(r.height_ft - target_ft), -r.height_m, r.timestamp),
        )

    def leaderboard_best(
        self,
        target_ft: float,
        ranking_mode: str = "closest",
    ) -> list[tuple[ThrowRecord, int]]:
        """Return [(best_record, total_attempts)] per student, sorted by rank."""
        grouped: dict[str, list[ThrowRecord]] = {}
        for rec in self.records:
            grouped.setdefault(rec.student_key, []).append(rec)

        best_entries: list[tuple[ThrowRecord, int]] = []
        effective_mode = "closest" if ranking_mode == "latest" else ranking_mode
        for group in grouped.values():
            ranked_group = self.rank_records(group, target_ft=target_ft, ranking_mode=effective_mode)
            best_entries.append((ranked_group[0], len(group)))

        if ranking_mode == "highest":
            best_entries.sort(key=lambda item: (-item[0].height_m, item[0].timestamp))
        elif ranking_mode == "latest":
            best_entries.sort(key=lambda item: item[0].timestamp, reverse=True)
        else:
            best_entries.sort(
                key=lambda item: (abs(item[0].height_ft - target_ft), -item[0].height_m, item[0].timestamp)
            )
        return best_entries

    def sync(self, target_ft: float, ranking_mode: str = "closest") -> bool:
        """Persist current records to both CSV and formatted Excel (.xlsx)."""
        self.last_sync_error = ""
        self.csv_path.parent.mkdir(parents=True, exist_ok=True)
        ok = True

        try:
            self.export_csv(self.csv_path)
        except OSError as exc:
            self.last_sync_error = f"CSV locked/error: {exc}"
            ok = False

        try:
            self.export_xlsx(self.xlsx_path, target_ft=target_ft, ranking_mode=ranking_mode)
        except OSError as exc:
            # Often happens on Windows when the user currently has the .xlsx open in Excel
            msg = "Excel file is open in another app (CSV still saved)"
            self.last_sync_error = msg if isinstance(exc, PermissionError) else f"Excel save error: {exc}"
            ok = False

        return ok

    def export_csv(self, destination: Path) -> None:
        destination.parent.mkdir(parents=True, exist_ok=True)
        with destination.open("w", newline="", encoding="utf-8-sig") as f:
            writer = csv.writer(f)
            writer.writerow(self.CSV_HEADERS)
            for rec in self.records:
                writer.writerow(
                    [
                        rec.record_id,
                        rec.student_name,
                        rec.class_section,
                        rec.attempt,
                        f"{rec.height_ft:.2f}",
                        f"{rec.height_cm:.1f}",
                        f"{rec.height_m:.4f}",
                        rec.sensor,
                        rec.timestamp,
                    ]
                )

    def export_xlsx(
        self,
        destination: Path,
        target_ft: float,
        ranking_mode: str = "closest",
    ) -> None:
        """Write a clean, multi-sheet, styled .xlsx workbook."""
        destination.parent.mkdir(parents=True, exist_ok=True)

        # Sheet 1: Leaderboard (Best per Student)
        lb_headers = [
            "Rank",
            "Student Name",
            "Class / Section",
            "Best Height (ft)",
            "Best Height (cm)",
            "Best Height (m)",
            f"Diff vs {target_ft:.2f} ft",
            "Attempts",
            "Recorded At",
        ]
        lb_rows: list[list[tuple[str, object, int]]] = []
        for rank, (rec, attempts) in enumerate(
            self.leaderboard_best(target_ft=target_ft, ranking_mode=ranking_mode), start=1
        ):
            diff_ft = round(rec.height_ft - target_ft, 2)
            lb_rows.append(
                [
                    ("n", rank, 2),
                    ("s", rec.student_name, 1),
                    ("s", rec.class_section or "-", 1),
                    ("n", round(rec.height_ft, 2), 3),
                    ("n", round(rec.height_cm, 1), 4),
                    ("n", round(rec.height_m, 3), 5),
                    ("n", diff_ft, 6),
                    ("n", attempts, 2),
                    ("s", rec.timestamp, 1),
                ]
            )

        # Sheet 2: All Throws (chronological / full log)
        all_headers = [
            "#",
            "Student Name",
            "Class / Section",
            "Attempt",
            "Height (ft)",
            "Height (cm)",
            "Height (m)",
            f"Diff vs {target_ft:.2f} ft",
            "Sensor",
            "Timestamp",
        ]
        all_rows: list[list[tuple[str, object, int]]] = []
        for idx, rec in enumerate(self.records, start=1):
            diff_ft = round(rec.height_ft - target_ft, 2)
            all_rows.append(
                [
                    ("n", idx, 2),
                    ("s", rec.student_name, 1),
                    ("s", rec.class_section or "-", 1),
                    ("n", rec.attempt, 2),
                    ("n", round(rec.height_ft, 2), 3),
                    ("n", round(rec.height_cm, 1), 4),
                    ("n", round(rec.height_m, 3), 5),
                    ("n", diff_ft, 6),
                    ("s", rec.sensor, 1),
                    ("s", rec.timestamp, 1),
                ]
            )

        sheets = [
            ("Leaderboard", lb_headers, lb_rows, [8, 24, 16, 16, 17, 15, 16, 10, 21]),
            ("All Throws", all_headers, all_rows, [7, 24, 16, 10, 14, 15, 14, 16, 12, 21]),
        ]
        _write_xlsx_workbook(destination, sheets)


# ============================================================================
#  ZERO-DEPENDENCY OPENXML (.XLSX) WRITER
# ============================================================================
def _col_letter(col_idx: int) -> str:
    """Convert 1-based column index to Excel column letters (1 -> A, 27 -> AA)."""
    letters = []
    n = col_idx
    while n > 0:
        n, rem = divmod(n - 1, 26)
        letters.append(chr(65 + rem))
    return "".join(reversed(letters))


def _build_sheet_xml(
    headers: list[str],
    rows: list[list[tuple[str, object, int]]],
    col_widths: list[int],
) -> str:
    cols_xml = "".join(
        f'<col min="{i}" max="{i}" width="{w}" customWidth="1"/>'
        for i, w in enumerate(col_widths, start=1)
    )

    # Row 1: Styled header row (style index 7 = bold white on dark navy)
    header_cells = []
    for c_idx, title in enumerate(headers, start=1):
        ref = f"{_col_letter(c_idx)}1"
        header_cells.append(
            f'<c r="{ref}" t="inlineStr" s="7"><is><t>{xml_escape(title)}</t></is></c>'
        )
    row_xml_parts = [f'<row r="1" ht="24" customHeight="1">{"".join(header_cells)}</row>']

    # Data rows (zebra tint uses style + 7 for alternate rows? Keep crisp clean styles 1..6 + alt 8..13)
    for r_offset, row in enumerate(rows, start=2):
        alt = (r_offset % 2) == 1
        cells = []
        for c_idx, (cell_type, value, base_style) in enumerate(row, start=1):
            ref = f"{_col_letter(c_idx)}{r_offset}"
            style_id = base_style + 7 if alt else base_style
            if cell_type == "n":
                cells.append(f'<c r="{ref}" s="{style_id}"><v>{value}</v></c>')
            else:
                text = xml_escape(str(value))
                cells.append(
                    f'<c r="{ref}" t="inlineStr" s="{style_id}"><is><t>{text}</t></is></c>'
                )
        row_xml_parts.append(f'<row r="{r_offset}" ht="20" customHeight="1">{"".join(cells)}</row>')

    last_col = _col_letter(len(headers))
    last_row = max(1, len(rows) + 1)

    return (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<worksheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">'
        '<sheetViews><sheetView workbookViewId="0">'
        '<pane ySplit="1" topLeftCell="A2" activePane="bottomLeft" state="frozen"/>'
        "</sheetView></sheetViews>"
        '<sheetFormatPr defaultRowHeight="20"/>'
        f"<cols>{cols_xml}</cols>"
        f'<sheetData>{"".join(row_xml_parts)}</sheetData>'
        f'<autoFilter ref="A1:{last_col}{last_row}"/>'
        "</worksheet>"
    )


def _styles_xml() -> str:
    """Define clean Excel styles: header, normal/zebra text, int, 0.00, 0.0, 0.000, signed diff."""
    # Style indices:
    # 0 = default
    # Normal row (white fill=0):
    #   1 = text, 2 = int centered, 3 = 0.00 (ft), 4 = 0.0 (cm), 5 = 0.000 (m), 6 = +0.00;-0.00;0.00
    # 7 = Header (bold white on deep navy fill=2)
    # Zebra row (soft slate fill=3):
    #   8 = text, 9 = int centered, 10 = 0.00, 11 = 0.0, 12 = 0.000, 13 = +0.00;-0.00;0.00
    return (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<styleSheet xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main">'
        '<numFmts count="4">'
        '<numFmt numFmtId="164" formatCode="0.00"/>'
        '<numFmt numFmtId="165" formatCode="0.0"/>'
        '<numFmt numFmtId="166" formatCode="0.000"/>'
        '<numFmt numFmtId="167" formatCode="+0.00;-0.00;0.00"/>'
        "</numFmts>"
        '<fonts count="2">'
        '<font><sz val="11"/><color rgb="FF0F172A"/><name val="Calibri"/></font>'
        '<font><b/><sz val="11"/><color rgb="FFFFFFFF"/><name val="Calibri"/></font>'
        "</fonts>"
        '<fills count="4">'
        '<fill><patternFill patternType="none"/></fill>'
        '<fill><patternFill patternType="gray125"/></fill>'
        '<fill><patternFill patternType="solid"><fgColor rgb="FF0F172A"/></patternFill></fill>'
        '<fill><patternFill patternType="solid"><fgColor rgb="FFF1F5F9"/></patternFill></fill>'
        "</fills>"
        '<borders count="2">'
        "<border><left/><right/><top/><bottom/><diagonal/></border>"
        '<border>'
        '<left style="thin"><color rgb="FFE2E8F0"/></left>'
        '<right style="thin"><color rgb="FFE2E8F0"/></right>'
        '<top style="thin"><color rgb="FFE2E8F0"/></top>'
        '<bottom style="thin"><color rgb="FFE2E8F0"/></bottom>'
        "<diagonal/></border>"
        "</borders>"
        '<cellStyleXfs count="1"><xf numFmtId="0" fontId="0" fillId="0" borderId="0"/></cellStyleXfs>'
        '<cellXfs count="14">'
        # 0: default
        '<xf numFmtId="0" fontId="0" fillId="0" borderId="0" xfId="0"/>'
        # 1..6: normal rows
        '<xf numFmtId="0" fontId="0" fillId="0" borderId="1" xfId="0" applyBorder="1" applyAlignment="1"><alignment vertical="center"/></xf>'
        '<xf numFmtId="1" fontId="0" fillId="0" borderId="1" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>'
        '<xf numFmtId="164" fontId="0" fillId="0" borderId="1" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        '<xf numFmtId="165" fontId="0" fillId="0" borderId="1" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        '<xf numFmtId="166" fontId="0" fillId="0" borderId="1" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        '<xf numFmtId="167" fontId="0" fillId="0" borderId="1" xfId="0" applyNumberFormat="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        # 7: header row
        '<xf numFmtId="0" fontId="1" fillId="2" borderId="1" xfId="0" applyFont="1" applyFill="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>'
        # 8..13: zebra rows
        '<xf numFmtId="0" fontId="0" fillId="3" borderId="1" xfId="0" applyFill="1" applyBorder="1" applyAlignment="1"><alignment vertical="center"/></xf>'
        '<xf numFmtId="1" fontId="0" fillId="3" borderId="1" xfId="0" applyNumberFormat="1" applyFill="1" applyBorder="1" applyAlignment="1"><alignment horizontal="center" vertical="center"/></xf>'
        '<xf numFmtId="164" fontId="0" fillId="3" borderId="1" xfId="0" applyNumberFormat="1" applyFill="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        '<xf numFmtId="165" fontId="0" fillId="3" borderId="1" xfId="0" applyNumberFormat="1" applyFill="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        '<xf numFmtId="166" fontId="0" fillId="3" borderId="1" xfId="0" applyNumberFormat="1" applyFill="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        '<xf numFmtId="167" fontId="0" fillId="3" borderId="1" xfId="0" applyNumberFormat="1" applyFill="1" applyBorder="1" applyAlignment="1"><alignment horizontal="right" vertical="center"/></xf>'
        "</cellXfs>"
        "</styleSheet>"
    )


def _write_xlsx_workbook(
    destination: Path,
    sheets: list[tuple[str, list[str], list[list[tuple[str, object, int]]], list[int]]],
) -> None:
    sheet_overrides = "".join(
        f'<Override PartName="/xl/worksheets/sheet{i}.xml" '
        'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml"/>'
        for i in range(1, len(sheets) + 1)
    )
    content_types = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">'
        '<Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>'
        '<Default Extension="xml" ContentType="application/xml"/>'
        '<Override PartName="/xl/workbook.xml" '
        'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml"/>'
        '<Override PartName="/xl/styles.xml" '
        'ContentType="application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml"/>'
        f"{sheet_overrides}"
        "</Types>"
    )

    root_rels = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        '<Relationship Id="rId1" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument" '
        'Target="xl/workbook.xml"/>'
        "</Relationships>"
    )

    sheet_entries = "".join(
        f'<sheet name="{xml_escape(name)}" sheetId="{i}" r:id="rId{i}"/>'
        for i, (name, _, _, _) in enumerate(sheets, start=1)
    )
    workbook_xml = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<workbook xmlns="http://schemas.openxmlformats.org/spreadsheetml/2006/main" '
        'xmlns:r="http://schemas.openxmlformats.org/officeDocument/2006/relationships">'
        f"<sheets>{sheet_entries}</sheets>"
        "</workbook>"
    )

    wb_rels_items = "".join(
        f'<Relationship Id="rId{i}" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet" '
        f'Target="worksheets/sheet{i}.xml"/>'
        for i in range(1, len(sheets) + 1)
    )
    style_rid = len(sheets) + 1
    workbook_rels = (
        '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">'
        f"{wb_rels_items}"
        f'<Relationship Id="rId{style_rid}" '
        'Type="http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles" '
        'Target="styles.xml"/>'
        "</Relationships>"
    )

    tmp_path = destination.with_suffix(".tmp.xlsx")
    with zipfile.ZipFile(tmp_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
        zf.writestr("[Content_Types].xml", content_types)
        zf.writestr("_rels/.rels", root_rels)
        zf.writestr("xl/workbook.xml", workbook_xml)
        zf.writestr("xl/_rels/workbook.xml.rels", workbook_rels)
        zf.writestr("xl/styles.xml", _styles_xml())
        for i, (_, headers, rows, widths) in enumerate(sheets, start=1):
            zf.writestr(f"xl/worksheets/sheet{i}.xml", _build_sheet_xml(headers, rows, widths))
    tmp_path.replace(destination)
