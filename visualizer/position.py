# /// script
# dependencies = ["pyserial", "numpy", "matplotlib"]
# ///

import collections
import re
import sys
import time
import numpy as np
import matplotlib.pyplot as plt
import serial
from serial.tools import list_ports
import csv
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

# --- Configuration ---
PORT = None          # Set e.g. "/dev/cu.usbmodem1103" or leave None to auto-detect
BAUD = 460800 

ROWS = 128            # Range bins (samples_per_chirp / 2)
COLS = 32            # Doppler bins (chirps_per_frame)
TOTAL_BINS = ROWS * COLS

TRAIL_SIZE = 30      # Number of recent smoothed (x, y) points to keep
MAX_RANGE = 1.5      # Initial meters scale around the sensor
PRINT_XY = False     # Set True to also echo filtered x, y values to console

RECORD_CSV = True
RECORDINGS_DIR = Path("./recordings")

# --- Noise / Spike Filtering ---
MAX_JUMP_M = 0.80    # Reject points jumping farther than this from the last accepted point
MAX_REJECTED = 5     # Re-anchor if this many points in a row are rejected (e.g., you moved fast)
SMOOTH_ALPHA = 0.35  # 0.0..1.0: lower = smoother/slower, 1.0 = no smoothing (raw)
SHOW_RAW_GHOSTS = True

XY_RE = re.compile(r"x=([+-]?\d+(?:\.\d+)?)\s*,\s*y=([+-]?\d+(?:\.\d+)?)", re.IGNORECASE)


class XYTracker:
    def __init__(
        self,
        trail_len: int = TRAIL_SIZE,
        max_jump_m: float = MAX_JUMP_M,
        max_rejected: int = MAX_REJECTED,
        alpha: float = SMOOTH_ALPHA,
    ) -> None:
        self.max_jump_m = max_jump_m
        self.max_rejected = max_rejected
        self.alpha = max(0.0, min(1.0, alpha))

        self.latest: tuple[float, float] | None = None
        self.trail: collections.deque[tuple[float, float]] = collections.deque(maxlen=trail_len)
        self.raw_recent: collections.deque[tuple[float, float]] = collections.deque(maxlen=15)
        self._anchor: tuple[float, float] | None = None
        self._rejected_streak: int = 0
        self.updates: int = 0
        self.rejected_count: int = 0

    def _accept_point(self, x_raw: float, y_raw: float) -> tuple[float, float]:
        if self._anchor is None:
            sx, sy = x_raw, y_raw
        else:
            ax, ay = self._anchor
            dist = float(np.hypot(x_raw - ax, y_raw - ay))

            if dist > self.max_jump_m and self._rejected_streak < self.max_rejected:
                self._rejected_streak += 1
                self.rejected_count += 1
                return self.latest if self.latest is not None else (ax, ay)

            self._rejected_streak = 0
            prev_x, prev_y = self.latest if self.latest is not None else (x_raw, y_raw)
            sx = prev_x + self.alpha * (x_raw - prev_x)
            sy = prev_y + self.alpha * (y_raw - prev_y)

        self._anchor = (sx, sy)
        self.latest = (sx, sy)
        self.trail.append((sx, sy))
        self.updates += 1
        return (sx, sy)

    def record_line(self, line: str) -> tuple[float, float, float, float, bool] | None:
        match = XY_RE.search(line)
        if not match:
            return None

        x_raw = float(match.group(1))
        y_raw = float(match.group(2))
        self.raw_recent.append((x_raw, y_raw))

        prev_rejected = self.rejected_count
        sx, sy = self._accept_point(x_raw, y_raw)
        rejected = self.rejected_count > prev_rejected

        if PRINT_XY:
            print(f"x={sx:.2f}, y={sy:.2f}", flush=True)

        return (x_raw, y_raw, sx, sy, rejected)


def find_port(requested: str | None) -> str:
    ports = list(list_ports.comports())
    print("Available serial ports:")
    for p in ports:
        print(f"  {p.device} - {p.description}")

    if requested:
        return requested
    if not ports:
        sys.exit("No serial ports found. Connect the board and set PORT.")
    for p in ports:
        if "usbmodem" in p.device.lower():
            return p.device
    return ports[0].device


def poll_serial(
    ser: serial.Serial,
    tracker: XYTracker,
    on_sample: Callable[[float, float, float, float, bool], None] | None = None,
) -> None:
    """Drain available serial lines briefly so the plot stays responsive."""
    in_frame = False
    values_seen = 0

    deadline = time.monotonic() + 0.05
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            if not in_frame:
                return
            continue

        line = raw.decode("utf-8", errors="ignore").strip()
        if not line:
            continue

        sample = tracker.record_line(line)
        if sample is not None:
            if on_sample is not None:
                on_sample(*sample)
            continue

        if line.startswith("NEWFRAME:"):
            in_frame = True
            values_seen = 0
            continue

        if in_frame:
            for token in line.split():
                try:
                    float(token)
                    values_seen += 1
                except ValueError:
                    pass
            if values_seen >= TOTAL_BINS:
                in_frame = False


def main() -> None:
    port = find_port(PORT)
    print(f"Opening {port} at {BAUD} baud...")
    ser = serial.Serial(port, BAUD, timeout=0.05)
    tracker = XYTracker()
    
    csv_file = None
    on_sample = None
    if RECORD_CSV:
        RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
        csv_path = RECORDINGS_DIR / f"{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
        csv_file = csv_path.open("w", newline="", encoding="utf-8")
        writer = csv.writer(csv_file)
        writer.writerow(["timestamp", "x_raw", "y_raw", "x_smooth", "y_smooth", "rejected"])
        print(f"Recording to {csv_path}")

        #callback function for writing csv file
        def on_sample(x_raw: float, y_raw: float, sx: float, sy: float, rejected: bool) -> None:
            writer.writerow([
                datetime.now().isoformat(timespec="milliseconds"),
                x_raw,
                y_raw,
                round(sx, 4),
                round(sy, 4),
                int(rejected),
            ])
            csv_file.flush()
    
    plt.ion()
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    fig.canvas.manager.set_window_title("Live X-Y Position")

    ax.set_title("Live X-Y Position (Filtered)")
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.set_xlim(-MAX_RANGE, MAX_RANGE)
    ax.set_ylim(-0.2, MAX_RANGE * 1.5)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", alpha=0.6)
    ax.axhline(0, color="gray", linewidth=0.8)
    ax.axvline(0, color="gray", linewidth=0.8)

    ax.scatter([0.0], [0.0], c="black", marker="^", s=90, zorder=4, label="Sensor (0, 0)")
    (raw_pts,) = ax.plot(
        [], [], "x", color="slategray", markersize=5, alpha=0.35, label="Raw (recent)"
    )
    (trail_line,) = ax.plot(
        [], [], "-o", color="tab:orange", markersize=4, linewidth=1.5, alpha=0.8, label="Smoothed Trail"
    )
    (current_pt,) = ax.plot([], [], "o", color="crimson", markersize=10, zorder=5, label="Current")
    xy_annot = ax.annotate(
        "",
        xy=(0.0, 0.0),
        xytext=(8, 8),
        textcoords="offset points",
        fontsize=9,
        fontweight="bold",
        color="crimson",
    )
    ax.legend(loc="upper right")
    fig.tight_layout()

    plt.show(block=False)
    plt.pause(0.1)

    try:
        while plt.fignum_exists(fig.number):
            prev_updates = tracker.updates
            prev_rejected = tracker.rejected_count
            poll_serial(ser, tracker, on_sample)

            if (tracker.updates != prev_updates or tracker.rejected_count != prev_rejected) and tracker.latest is not None:
                xs = [pt[0] for pt in tracker.trail]
                ys = [pt[1] for pt in tracker.trail]
                cx, cy = tracker.latest

                if SHOW_RAW_GHOSTS and tracker.raw_recent:
                    raw_pts.set_data(
                        [pt[0] for pt in tracker.raw_recent],
                        [pt[1] for pt in tracker.raw_recent],
                    )
                else:
                    raw_pts.set_data([], [])

                trail_line.set_data(xs, ys)
                current_pt.set_data([cx], [cy])
                xy_annot.set_position((cx, cy))
                xy_annot.xy = (cx, cy)
                xy_annot.set_text(f"({cx:.2f}, {cy:.2f}) [drop:{tracker.rejected_count}]")

                x_min, x_max = ax.get_xlim()
                y_min, y_max = ax.get_ylim()
                pad = 0.25
                if cx < x_min + pad or cx > x_max - pad:
                    span = max(abs(cx) + pad, MAX_RANGE)
                    ax.set_xlim(-span, span)
                if cy < y_min + pad or cy > y_max - pad:
                    ax.set_ylim(min(y_min, cy - pad), max(y_max, cy + pad))

                fig.canvas.draw_idle()

            plt.pause(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        if csv_file is not None:
            csv_file.close()


if __name__ == "__main__":
    main()
