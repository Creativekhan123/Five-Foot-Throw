"""Entry point for the Smart Height Tracker desktop application."""

import sys

try:
    from gui import SmartHeightTrackerApp
except ModuleNotFoundError as exc:
    print(f"[ERROR] Missing dependency: {exc}")
    print("Run using the project virtual environment:")
    print(r"    .venv\Scripts\python.exe main.py")
    sys.exit(1)


def main() -> None:
    app = SmartHeightTrackerApp()
    app.mainloop()


if __name__ == "__main__":
    main()
