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
PORT = None              # Set e.g. "/dev/cu.usbmodem1103" or leave None to auto-detect
BAUD = 460800

HM_NX = 22               # Default fallback if header omitted
HM_NY = 44
HM_X_MIN = -2.75          # Meters (left/right)
HM_X_MAX = 2.75
HM_Y_MIN = 0.0           # Meters (forward)
HM_Y_MAX = 11.0

#HM_NX = 24               # Default fallback if header omitted
#HM_NY = 18
#
#HM_X_MIN = -3.0          # Meters (left/right)
#HM_X_MAX = 3.0
#HM_Y_MIN = 0.0           # Meters (forward)
#HM_Y_MAX = 4.5

SMOOTH_VISUAL = True
CMAP = "hot"
OVERLAY_XY = True
TRAIL_SIZE = 20

ROWS = 64
COLS = 32
TOTAL_BINS = ROWS * COLS

NUM_RE = re.compile(r"[+-]?\d+(?:\.\d+)?")
XY_RE = re.compile(r"x=([+-]?\d+(?:\.\d+)?)\s*,\s*y=([+-]?\d+(?:\.\d+)?)", re.IGNORECASE)
SPARSE_RE = re.compile(r"HM_SPARSE:(\d+),(\d+):(.*)")


def smooth_2d(grid: np.ndarray) -> np.ndarray:
    """Lightweight 3x3 separable blur without requiring scipy."""
    kernel = np.array([1.0, 2.0, 1.0], dtype=np.float32)
    kernel /= kernel.sum()
    padded_x = np.pad(grid, ((0, 0), (1, 1)), mode="edge")
    blur_x = (
        kernel[0] * padded_x[:, :-2]
        + kernel[1] * padded_x[:, 1:-1]
        + kernel[2] * padded_x[:, 2:]
    )
    padded_y = np.pad(blur_x, ((1, 1), (0, 0)), mode="edge")
    return (
        kernel[0] * padded_y[:-2, :]
        + kernel[1] * padded_y[1:-1, :]
        + kernel[2] * padded_y[2:, :]
    )


def parse_sparse_heatmap(line: str, fallback_nx: int, fallback_ny: int) -> tuple[np.ndarray, int] | None:
    """Parse 'HM_SPARSE:nx,ny:idx:val,idx:val,...' into a zeroed grid."""
    m = SPARSE_RE.search(line)
    if not m:
        return None

    nx = int(m.group(1))
    ny = int(m.group(2))
    payload = m.group(3).strip()

    if nx <= 0 or ny <= 0:
        nx, ny = fallback_nx, fallback_ny

    grid = np.zeros((ny, nx), dtype=np.float32)
    total = nx * ny
    nnz = 0

    if payload:
        for entry in payload.split(","):
            entry = entry.strip()
            if not entry or ":" not in entry:
                continue
            idx_s, val_s = entry.split(":", 1)
            try:
                idx = int(idx_s)
                val = float(val_s)
            except ValueError:
                continue
            if 0 <= idx < total:
                gy, gx = divmod(idx, nx)
                grid[gy, gx] = val
                nnz += 1

    return grid, nnz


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


def poll_serial(ser: serial.Serial, state: dict, trail: collections.deque) -> None:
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

        parsed = parse_sparse_heatmap(line, HM_NX, HM_NY)
        if parsed is not None:
            grid, nnz = parsed
            state["heatmap"] = grid
            state["nnz"] = nnz
            state["dirty"] = True
            state["frames"] += 1
            continue

        if OVERLAY_XY:
            xy_matches = XY_RE.findall(line)
            if xy_matches:
                for xs, ys in xy_matches:
                    trail.append((float(xs), float(ys)))
                state["dirty"] = True
                continue

        if line.startswith("NEWFRAME:"):
            in_frame = True
            values_seen = 0
            continue

        if in_frame:
            for token in line.split():
                if NUM_RE.fullmatch(token):
                    values_seen += 1
            if values_seen >= TOTAL_BINS:
                in_frame = False


def main() -> None:
    port = find_port(PORT)
    print(f"Opening {port} at {BAUD} baud...")
    ser = serial.Serial(port, BAUD, timeout=0.05)

    state = {
        "heatmap": np.zeros((HM_NY, HM_NX), dtype=np.float32),
        "dirty": False,
        "frames": 0,
        "nnz": 0,
    }
    trail: collections.deque[tuple[float, float]] = collections.deque(maxlen=TRAIL_SIZE)

    plt.ion()
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    fig.canvas.manager.set_window_title("Radar Occupancy Heatmap (Sparse)")

    hm_img = ax.imshow(
        state["heatmap"],
        origin="lower",
        extent=[HM_X_MIN, HM_X_MAX, HM_Y_MIN, HM_Y_MAX],
        cmap=CMAP,
        interpolation="bilinear" if SMOOTH_VISUAL else "nearest",
        aspect="auto",
        vmin=0.0,
        vmax=1.0,
    )
    cbar = fig.colorbar(hm_img, ax=ax, label="Accumulated Activity")

    ax.set_title("Radar Position Heatmap (Sparse UART)")
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.axhline(0, color="white", linewidth=0.8, alpha=0.5)
    ax.axvline(0, color="white", linewidth=0.8, alpha=0.5)
    ax.scatter([0.0], [0.0], c="cyan", marker="^", s=90, zorder=4, label="Sensor (0, 0)")

    (trail_line,) = ax.plot([], [], "-o", color="lime", markersize=4, linewidth=1.5, label="XY")
    if OVERLAY_XY:
        ax.legend(loc="upper right")

    status = ax.text(
        0.02, 0.97, "Frames: 0 | NNZ: 0", transform=ax.transAxes, va="top", fontsize=9,
        color="white", bbox=dict(boxstyle="round,pad=0.25", facecolor="black", alpha=0.65)
    )
    fig.tight_layout()

    plt.show(block=False)
    plt.pause(0.1)

    try:
        while plt.fignum_exists(fig.number):
            poll_serial(ser, state, trail)

            if state["dirty"]:
                state["dirty"] = False
                grid = state["heatmap"]
                display_grid = smooth_2d(grid) if SMOOTH_VISUAL else grid

                hm_img.set_data(display_grid)
                vmax = max(float(display_grid.max()), 1.0)
                hm_img.set_clim(0.0, vmax)

                if OVERLAY_XY and trail:
                    trail_line.set_data([p[0] for p in trail], [p[1] for p in trail])

                status.set_text(
                    f"Frames: {state['frames']} | NNZ: {state['nnz']} | Max: {display_grid.max():.0f}"
                )
                fig.canvas.draw_idle()

            plt.pause(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        cbar.remove()


if __name__ == "__main__":
    main()
