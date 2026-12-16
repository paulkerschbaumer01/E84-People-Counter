# /// script
# dependencies = ["pyserial", "numpy", "matplotlib"]
# ///

import sys
import numpy as np
import matplotlib.pyplot as plt
import serial
from serial.tools import list_ports

# --- Configuration ---
PORT = None      # Set e.g. "/dev/cu.usbmodem1103" or leave None to auto-detect
BAUD = 115200
USE_DB = True    # True = dB scale (20*log10), False = linear magnitude
VMIN = 50.0      # Fixed lower color limit (use ~0.0 if USE_DB = False)
VMAX = 95.0      # Fixed upper color limit (use ~20000.0 if USE_DB = False)

ROWS = 32        # Range bins (samples_per_chirp / 2)
COLS = 32        # Doppler bins (chirps_per_frame)
TOTAL_BINS = ROWS * COLS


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


def read_frame(ser: serial.Serial) -> np.ndarray | None:
    while True:
        raw = ser.readline()
        if not raw:
            return None
        line = raw.decode("utf-8", errors="ignore").strip()
        if line.startswith("NEWFRAME:"):
            break

    values: list[float] = []
    while len(values) < TOTAL_BINS:
        raw = ser.readline()
        if not raw:
            return None
        line = raw.decode("utf-8", errors="ignore").strip()
        if line.startswith("NEWFRAME:"):
            values.clear()
            continue
        for token in line.split():
            try:
                values.append(float(token))
            except ValueError:
                pass

    frame = np.array(values[:TOTAL_BINS], dtype=np.float32).reshape(ROWS, COLS)
    return np.fft.fftshift(frame, axes=1)


def main() -> None:
    port = find_port(PORT)
    print(f"Opening {port} at {BAUD} baud (scale: {VMIN} to {VMAX})...")
    ser = serial.Serial(port, BAUD, timeout=0.2)

    plt.ion()
    fig, ax = plt.subplots(figsize=(7, 6))
    im = ax.imshow(
        np.full((ROWS, COLS), VMIN, dtype=np.float32),
        origin="lower",
        aspect="auto",
        cmap="inferno",
        extent=[-COLS // 2, COLS // 2 - 1, 0, ROWS - 1],
        vmin=VMIN,
        vmax=VMAX,
    )
    cbar = fig.colorbar(im, ax=ax)
    cbar.set_label("Magnitude (dB)" if USE_DB else "Magnitude")
    ax.set_title("BGT60TR13C Range-Doppler Map")
    ax.set_xlabel("Doppler Bin (0 = Stationary, - = Approaching, + = Receding)")
    ax.set_ylabel("Range Bin (0 = Near, 31 = Far)")
    ax.axvline(0, color="cyan", linestyle="--", linewidth=0.8, alpha=0.6)
    plt.tight_layout()

    plt.show(block=False)
    plt.pause(0.1)

    try:
        while plt.fignum_exists(fig.number):
            rd = read_frame(ser)
            if rd is not None:
                disp = 20.0 * np.log10(rd + 1.0) if USE_DB else rd
                im.set_data(disp)
                fig.canvas.draw_idle()

            plt.pause(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()


if __name__ == "__main__":
    main()