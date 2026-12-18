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

# --- Configuration ---
PORT = None          # Set e.g. "/dev/cu.usbmodem1103" or leave None to auto-detect
BAUD = 115200
USE_DB = True        # True = dB scale (20*log10), False = linear magnitude
VMIN = 50.0          # Fixed lower color limit (use ~0.0 if USE_DB = False)
VMAX = 95.0          # Fixed upper color limit (use ~20000.0 if USE_DB = False)

ROWS = 64            # Range bins (samples_per_chirp / 2)
COLS = 32            # Doppler bins (chirps_per_frame)
TOTAL_BINS = ROWS * COLS

HISTORY_SIZE = 10    # Number of recent motion readings to show
MAX_DISTANCE = 5.0   # Meters; used to scale the live distance bar
PRINT_MOTION = False # Set True to also echo motion lines to the console

DISTANCE_RE = re.compile(r"motion\s+at\s+distance\s+([+-]?\d+(?:\.\d+)?)", re.IGNORECASE)


class MotionTracker:
    def __init__(self, maxlen: int = HISTORY_SIZE) -> None:
        self.latest: float | None = None
        self.last_ts: str | None = None
        self.history: collections.deque[tuple[str, float]] = collections.deque(maxlen=maxlen)

    def record_line(self, line: str) -> bool:
        match = DISTANCE_RE.search(line)
        if not match:
            return False
        value = float(match.group(1))
        ts = time.strftime("%H:%M:%S")
        self.latest = value
        self.last_ts = ts
        self.history.append((ts, value))
        if PRINT_MOTION:
            print(f"[{ts}] motion at distance {value:.2f}", flush=True)
        return True

    def format_panel_text(self, max_distance: float = MAX_DISTANCE) -> str:
        if self.latest is None:
            header = "Latest Distance: waiting..."
            bar_line = f"[{'-' * 20}] 0.00-{max_distance:.2f}m"
        else:
            ratio = max(0.0, min(1.0, self.latest / max_distance))
            filled = int(round(ratio * 20))
            bar = "#" * filled + "-" * (20 - filled)
            header = f"Latest Distance: {self.latest:.2f} m ({self.last_ts})"
            bar_line = f"[{bar}] max {max_distance:.2f}m"

        if not self.history:
            hist_block = "No history yet"
        else:
            hist_block = "\n".join(f"  {ts}  {val:6.2f} m" for ts, val in self.history)

        return f"{header}\n{bar_line}\n\nRecent History:\n{hist_block}"


class SparseFrameReader:
    def __init__(self, rows: int = ROWS, cols: int = COLS) -> None:
        self.rows = rows
        self.cols = cols
        self.total_bins = rows * cols
        self.buf = np.zeros(self.total_bins, dtype=np.float32)
        self.in_frame = False

    def feed_line(self, line: str) -> np.ndarray | None:
        if line.startswith("NEWFRAME:"):
            self.buf.fill(0.0)
            self.in_frame = True
            return None

        if not self.in_frame:
            return None

        if line == "ENDFRAME":
            self.in_frame = False
            frame = self.buf.reshape(self.rows, self.cols)
            return np.fft.fftshift(frame, axes=1)

        for token in line.split():
            if ":" not in token:
                continue
            idx_str, val_str = token.split(":", 1)
            try:
                idx = int(idx_str)
                val = float(val_str)
            except ValueError:
                continue
            if 0 <= idx < self.total_bins:
                self.buf[idx] = val

        return None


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
    ser: serial.Serial, tracker: MotionTracker, frame_reader: SparseFrameReader
) -> np.ndarray | None:
    """
    Short-timeout serial reader that updates `tracker` for any `motion at distance <val>`
    lines seen, and returns a shifted Range-Doppler frame when `ENDFRAME` arrives.
    """
    deadline = time.monotonic() + 0.05
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            return None

        line = raw.decode("utf-8", errors="ignore").strip()
        if not line:
            continue

        if tracker.record_line(line):
            continue

        frame = frame_reader.feed_line(line)
        if frame is not None:
            return frame

    return None


def main() -> None:
    port = find_port(PORT)
    print(f"Opening {port} at {BAUD} baud (scale: {VMIN} to {VMAX})...")
    ser = serial.Serial(port, BAUD, timeout=0.05)
    tracker = MotionTracker(maxlen=HISTORY_SIZE)
    frame_reader = SparseFrameReader(rows=ROWS, cols=COLS)

    plt.ion()
    fig, (ax_im, ax_info) = plt.subplots(
        1, 2, figsize=(10.5, 6), gridspec_kw={"width_ratios": [2.4, 1.0]}
    )

    im = ax_im.imshow(
        np.full((ROWS, COLS), VMIN, dtype=np.float32),
        origin="lower",
        aspect="auto",
        cmap="inferno",
        extent=[-COLS // 2, COLS // 2 - 1, 0, ROWS - 1],
        vmin=VMIN,
        vmax=VMAX,
    )
    cbar = fig.colorbar(im, ax=ax_im)
    cbar.set_label("Magnitude (dB)" if USE_DB else "Magnitude")
    ax_im.set_title("BGT60TR13C Range-Doppler Map")
    ax_im.set_xlabel("Doppler Bin (0 = Stationary, - = Approaching, + = Receding)")
    ax_im.set_ylabel("Range Bin (0 = Near, 31 = Far)")
    ax_im.axvline(0, color="cyan", linestyle="--", linewidth=0.8, alpha=0.6)

    ax_info.axis("off")
    ax_info.set_title("Motion Tracker", loc="left", fontsize=11, fontweight="bold")
    info_text = ax_info.text(
        0.02,
        0.95,
        tracker.format_panel_text(),
        va="top",
        ha="left",
        family="monospace",
        fontsize=9.5,
        bbox=dict(boxstyle="round,pad=0.6", facecolor="#141414", edgecolor="#444444", alpha=0.95),
        color="#f0f0f0",
    )

    plt.tight_layout()
    plt.show(block=False)
    plt.pause(0.1)

    try:
        while plt.fignum_exists(fig.number):
            updated = False
            prev_latest = tracker.latest
            prev_len = len(tracker.history)

            rd = poll_serial(ser, tracker, frame_reader)
            if rd is not None:
                disp = 20.0 * np.log10(rd + 1.0) if USE_DB else rd
                im.set_data(disp)
                updated = True

            if tracker.latest != prev_latest or len(tracker.history) != prev_len:
                info_text.set_text(tracker.format_panel_text())
                updated = True

            if updated:
                fig.canvas.draw_idle()

            plt.pause(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()
