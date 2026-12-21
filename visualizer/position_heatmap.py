# /// script
# dependencies = ["pyserial", "numpy", "matplotlib"]
# ///

import argparse
import collections
import csv
import os
import re
import sys
import time
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
import serial
from serial.tools import list_ports

# --- Configuration ---
PORT = None              # Set e.g. "/dev/cu.usbmodem1103" or leave None to auto-detect
BAUD = 460800

HM_NX = 22               # Default fallback if header omitted
HM_NY = 44
HM_X_MIN = -2.75         # Meters (left/right)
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
            state["new_frame"] = True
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


def make_session_dirs(base_dir: Path, save_pngs: bool) -> tuple[Path, Path | None]:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = base_dir / f"run_{stamp}"
    session_dir.mkdir(parents=True, exist_ok=True)

    images_dir: Path | None = None
    if save_pngs:
        images_dir = base_dir / f"images_{stamp}"
        images_dir.mkdir(parents=True, exist_ok=True)

    return session_dir, images_dir


def append_heatmap_csv(
    csv_path: Path,
    frame_idx: int,
    timestamp_iso: str,
    timestamp_unix: float,
    grid: np.ndarray,
    nnz: int,
    png_rel_path: str,
    xy_point: tuple[float, float] | None,
) -> None:
    ny, nx = grid.shape
    flat = grid.ravel()
    nz_indices = np.flatnonzero(flat)
    sparse_payload = "|".join(f"{int(i)}:{flat[i]:g}" for i in nz_indices)
    actual_nnz = int(nz_indices.size)
    write_header = not csv_path.exists()

    with csv_path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.writer(f, delimiter=";")
        if write_header:
            writer.writerow(
                [
                    "frame",
                    "timestamp_iso",
                    "timestamp_unix",
                    "nx",
                    "ny",
                    "nnz",
                    "x_m",
                    "y_m",
                    "png_file",
                    "sparse_cells",
                ]
            )

        x_val = "" if xy_point is None else xy_point[0]
        y_val = "" if xy_point is None else xy_point[1]
        writer.writerow(
            [
                frame_idx,
                timestamp_iso,
                f"{timestamp_unix:.6f}",
                nx,
                ny,
                actual_nnz if actual_nnz != nnz else nnz,
                x_val,
                y_val,
                png_rel_path,
                sparse_payload,
            ]
        )


def save_heatmap_png(
    grid: np.ndarray,
    out_path: Path,
    frame_idx: int,
    timestamp_iso: str,
    nnz: int,
    trail: collections.deque[tuple[float, float]],
) -> None:
    display_grid = smooth_2d(grid) if SMOOTH_VISUAL else grid
    vmax = max(float(display_grid.max()), 1.0)

    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    img = ax.imshow(
        display_grid,
        origin="lower",
        extent=[HM_X_MIN, HM_X_MAX, HM_Y_MIN, HM_Y_MAX],
        cmap=CMAP,
        interpolation="bilinear" if SMOOTH_VISUAL else "nearest",
        aspect="auto",
        vmin=0.0,
        vmax=vmax,
    )
    fig.colorbar(img, ax=ax, label="Accumulated Activity")
    ax.set_title(f"Frame {frame_idx} — {timestamp_iso}")
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.axhline(0, color="white", linewidth=0.8, alpha=0.5)
    ax.axvline(0, color="white", linewidth=0.8, alpha=0.5)
    ax.scatter([0.0], [0.0], c="cyan", marker="^", s=90, zorder=4, label="Sensor (0, 0)")

    if OVERLAY_XY and trail:
        ax.plot([p[0] for p in trail], [p[1] for p in trail], "-o", color="lime", markersize=4, linewidth=1.5, label="XY")
        ax.legend(loc="upper right")

    ax.text(
        0.02,
        0.97,
        f"Frame: {frame_idx} | NNZ: {nnz} | Max: {display_grid.max():.0f}",
        transform=ax.transAxes,
        va="top",
        fontsize=9,
        color="white",
        bbox=dict(boxstyle="round,pad=0.25", facecolor="black", alpha=0.65),
    )
    fig.tight_layout()
    fig.savefig(out_path, dpi=150)
    plt.close(fig)


def record_live(port_override: str | None, baud: int, output_dir: Path, save_pngs: bool) -> None:
    port = find_port(port_override)
    session_dir, images_dir = make_session_dirs(output_dir, save_pngs=save_pngs)
    csv_path = session_dir / "heatmaps.csv"

    print(f"Opening {port} at {baud} baud...")
    print(f"Recording CSV to: {csv_path}")
    if save_pngs and images_dir is not None:
        print(f"Saving PNGs to: {images_dir}")

    ser = serial.Serial(port, baud, timeout=0.05)

    state = {
        "heatmap": np.zeros((HM_NY, HM_NX), dtype=np.float32),
        "dirty": False,
        "new_frame": False,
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

            if state["new_frame"]:
                state["new_frame"] = False
                now = datetime.now()
                ts_iso = now.isoformat(timespec="milliseconds")
                ts_file = now.strftime("%Y%m%d_%H%M%S_%f")[:-3]
                ts_unix = now.timestamp()
                frame_idx = state["frames"]
                grid = state["heatmap"].copy()
                nnz = state["nnz"]

                png_rel = ""
                if save_pngs and images_dir is not None:
                    png_name = f"frame_{frame_idx:06d}_{ts_file}.png"
                    png_path = images_dir / png_name
                    save_heatmap_png(grid, png_path, frame_idx, ts_iso, nnz, trail)
                    png_rel = os.path.relpath(png_path, session_dir)

                xy_latest = trail[-1] if trail else None
                append_heatmap_csv(csv_path, frame_idx, ts_iso, ts_unix, grid, nnz, png_rel, xy_latest)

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


def load_heatmaps_csv(csv_path: Path) -> list[dict]:
    """Load recorded heatmap rows from a ';'-delimited sparse (or legacy dense) CSV."""
    records: list[dict] = []
    with csv_path.open("r", newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f, delimiter=";")
        for row in reader:
            nx = int(row["nx"])
            ny = int(row["ny"])
            total = nx * ny
            grid = np.zeros((ny, nx), dtype=np.float32)

            if "sparse_cells" in row:
                payload = (row.get("sparse_cells") or "").strip()
                if payload:
                    for entry in payload.split("|"):
                        if ":" not in entry:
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
            else:
                values = np.array([float(row.get(f"v_{i}", 0.0) or 0.0) for i in range(total)], dtype=np.float32)
                grid = values.reshape((ny, nx))

            x_m = float(row["x_m"]) if row.get("x_m") not in (None, "") else None
            y_m = float(row["y_m"]) if row.get("y_m") not in (None, "") else None
            ts_unix = float(row["timestamp_unix"]) if row.get("timestamp_unix") not in (None, "") else None

            records.append(
                {
                    "frame": int(row["frame"]),
                    "timestamp_iso": row.get("timestamp_iso", ""),
                    "timestamp_unix": ts_unix,
                    "nnz": int(row.get("nnz", 0)),
                    "grid": grid,
                    "xy": (x_m, y_m) if (x_m is not None and y_m is not None) else None,
                }
            )
    return records


def replay_csv(
    csv_path: Path,
    timestep_s: float | None = None,
    use_recorded_dt: bool = True,
    loop: bool = False,
    speed: float = 1.0,
) -> None:
    """Replay a recorded heatmaps CSV using stored timestamp deltas by default."""
    records = load_heatmaps_csv(csv_path)
    if not records:
        sys.exit(f"No heatmap rows found in {csv_path}")

    first_grid = records[0]["grid"]
    trail: collections.deque[tuple[float, float]] = collections.deque(maxlen=TRAIL_SIZE)

    plt.ion()
    fig, ax = plt.subplots(figsize=(7.2, 6.4))
    fig.canvas.manager.set_window_title(f"Replay: {csv_path.name}")

    hm_img = ax.imshow(
        first_grid,
        origin="lower",
        extent=[HM_X_MIN, HM_X_MAX, HM_Y_MIN, HM_Y_MAX],
        cmap=CMAP,
        interpolation="bilinear" if SMOOTH_VISUAL else "nearest",
        aspect="auto",
        vmin=0.0,
        vmax=1.0,
    )
    cbar = fig.colorbar(hm_img, ax=ax, label="Accumulated Activity")

    ax.set_title("Heatmap CSV Replay")
    ax.set_xlabel("X Position (m)")
    ax.set_ylabel("Y Position (m)")
    ax.axhline(0, color="white", linewidth=0.8, alpha=0.5)
    ax.axvline(0, color="white", linewidth=0.8, alpha=0.5)
    ax.scatter([0.0], [0.0], c="cyan", marker="^", s=90, zorder=4, label="Sensor (0, 0)")
    (trail_line,) = ax.plot([], [], "-o", color="lime", markersize=4, linewidth=1.5, label="XY")
    if OVERLAY_XY:
        ax.legend(loc="upper right")

    status = ax.text(
        0.02, 0.97, "", transform=ax.transAxes, va="top", fontsize=9,
        color="white", bbox=dict(boxstyle="round,pad=0.25", facecolor="black", alpha=0.65)
    )
    fig.tight_layout()
    plt.show(block=False)

    fixed_dt = 0.2 if timestep_s is None else max(timestep_s, 0.0)
    speed = max(speed, 1e-6)

    try:
        while plt.fignum_exists(fig.number):
            trail.clear()
            for i, rec in enumerate(records):
                if not plt.fignum_exists(fig.number):
                    return

                grid = rec["grid"]
                display_grid = smooth_2d(grid) if SMOOTH_VISUAL else grid
                hm_img.set_data(display_grid)
                vmax = max(float(display_grid.max()), 1.0)
                hm_img.set_clim(0.0, vmax)

                if OVERLAY_XY and rec["xy"] is not None:
                    trail.append(rec["xy"])
                    trail_line.set_data([p[0] for p in trail], [p[1] for p in trail])

                status.set_text(
                    f"Frame: {rec['frame']} ({i + 1}/{len(records)}) | {rec['timestamp_iso']} | Max: {display_grid.max():.0f}"
                )
                fig.canvas.draw_idle()

                if i + 1 < len(records):
                    t_cur = rec["timestamp_unix"]
                    t_next = records[i + 1]["timestamp_unix"]
                    if use_recorded_dt and t_cur is not None and t_next is not None:
                        dt = max((t_next - t_cur) / speed, 0.0)
                    else:
                        dt = fixed_dt / speed
                    plt.pause(max(dt, 0.001))

            if not loop:
                break
        plt.show(block=True)
    except KeyboardInterrupt:
        pass
    finally:
        cbar.remove()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Record and replay radar sparse heatmaps.")
    parser.add_argument("--port", default=PORT, help="Serial port override")
    parser.add_argument("--baud", type=int, default=BAUD, help="Serial baud rate")
    parser.add_argument("--output-dir", type=Path, default=Path("recordings"), help="Base directory for CSV and PNGs")
    parser.add_argument("--no-png", action="store_true", help="Disable per-frame PNG saving during live capture")
    parser.add_argument("--replay", type=Path, default=None, help="Path to a recorded heatmaps.csv to visualize")
    parser.add_argument("--dt", type=float, default=0.2, help="Fallback or fixed replay timestep in seconds")
    parser.add_argument(
        "--fixed-dt",
        action="store_true",
        help="Ignore stored timestamps and replay using --dt instead",
    )
    parser.add_argument("--speed", type=float, default=1.0, help="Replay speed multiplier")
    parser.add_argument("--loop", action="store_true", help="Loop CSV replay until window is closed")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if args.replay is not None:
        replay_csv(
            csv_path=args.replay,
            timestep_s=args.dt,
            use_recorded_dt=not args.fixed_dt,
            loop=args.loop,
            speed=args.speed,
        )
    else:
        record_live(
            port_override=args.port,
            baud=args.baud,
            output_dir=args.output_dir,
            save_pngs=not args.no_png,
        )


if __name__ == "__main__":
    main()
