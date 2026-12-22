# /// script
# dependencies = ["pyserial", "numpy", "matplotlib"]
# ///

import csv
from datetime import datetime
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np
import serial
from serial.tools import list_ports

PORT = None
BAUD = 460800
CHIRPS = 32
SAMPLES = 256
N_RANGE = SAMPLES // 2
RECORDINGS_DIR = Path(__file__).resolve().parent / "recordings"

TAGS = {
    b"RDMP": (2 * CHIRPS * SAMPLES * 4, "<f4", (2, CHIRPS, SAMPLES)),
    b"FDMP": (2 * N_RANGE * CHIRPS * 8, "<c8", (2, N_RANGE, CHIRPS)),
}

buf = bytearray()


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


def read_frame(ser: serial.Serial):
    while True:
        hits = [(i, t) for t in TAGS if (i := buf.find(t)) != -1]
        if hits:
            idx, tag = min(hits)
            nbytes, dtype, shape = TAGS[tag]
            start = idx + 4
            if len(buf) >= start + nbytes:
                payload = bytes(buf[start : start + nbytes])
                del buf[: start + nbytes]
                return tag.decode(), np.frombuffer(payload, dtype=dtype).reshape(shape).copy()
            read_n = start + nbytes - len(buf)
        else:
            # Keep the last 3 bytes in case a 4-byte sync tag splits across reads
            if len(buf) > 3:
                del buf[:-3]
            read_n = ser.in_waiting or 1024

        chunk = ser.read(read_n)
        if not chunk:
            return None, None
        buf.extend(chunk)


def to_rd(tag: str, arr: np.ndarray) -> np.ndarray:
    if tag == "FDMP":
        return arr
    x = arr - arr.mean(axis=2, keepdims=True)
    x = x * np.hanning(SAMPLES)[None, None, :]
    rng = np.fft.rfft(x, axis=2)[:, :, :N_RANGE]
    rng = rng * np.hanning(CHIRPS)[None, :, None]
    return np.fft.fft(rng, axis=1).transpose(0, 2, 1)


def csv_header(tag: str) -> list[str]:
    if tag == "RDMP":
        return ["frame", "timestamp", "tag", "rx", "chirp"] + [f"s{i}" for i in range(SAMPLES)]
    return (
        ["frame", "timestamp", "tag", "rx", "range_bin"]
        + [f"d{i}_{p}" for i in range(CHIRPS) for p in ("re", "im")]
    )


def write_frame(writer, frame_idx: int, ts: str, tag: str, arr: np.ndarray) -> None:
    for rx_i, rx_num in enumerate((2, 3)):
        if tag == "RDMP":
            for chirp in range(arr.shape[1]):
                writer.writerow([frame_idx, ts, tag, rx_num, chirp, *arr[rx_i, chirp].tolist()])
        else:
            for r in range(arr.shape[1]):
                # Reinterpret complex64 (<c8) as interleaved float32 (re, im) pairs
                writer.writerow([frame_idx, ts, tag, rx_num, r, *arr[rx_i, r].view("<f4").tolist()])


def main() -> None:
    plt.ion()
    fig, (ax_mag, ax_phi) = plt.subplots(1, 2, figsize=(11, 4.5))
    extent = [-CHIRPS // 2, CHIRPS // 2 - 1, 0, N_RANGE - 1]

    im_mag = ax_mag.imshow(
        np.zeros((N_RANGE, CHIRPS)), origin="lower", aspect="auto",
        cmap="inferno", extent=extent,
    )
    fig.colorbar(im_mag, ax=ax_mag, label="dB")
    ax_mag.set_xlabel("Doppler Bin")
    ax_mag.set_ylabel("Range Bin")
    ax_mag.axvline(0, color="cyan", ls="--", lw=0.7, alpha=0.5)

    phi_cmap = plt.get_cmap("twilight").copy()
    phi_cmap.set_bad("black")
    im_phi = ax_phi.imshow(
        np.full((N_RANGE, CHIRPS), np.nan), origin="lower", aspect="auto",
        cmap=phi_cmap, vmin=-np.pi, vmax=np.pi, extent=extent,
    )
    fig.colorbar(im_phi, ax=ax_phi, label="RX2 - RX3 Phase (rad)")
    ax_phi.set_xlabel("Doppler Bin")
    ax_phi.set_ylabel("Range Bin")
    ax_phi.axvline(0, color="cyan", ls="--", lw=0.7, alpha=0.5)

    fig.tight_layout()
    plt.show(block=False)
    plt.pause(0.05)

    csv_file = None
    writer = None
    locked_tag = None
    csv_path = None
    frame_idx = 0

    port = find_port(PORT)
    try:
        with serial.Serial(port, BAUD, timeout=0.6) as ser:
            while plt.fignum_exists(fig.number):
                tag, arr = read_frame(ser)
                if tag is None:
                    plt.pause(0.01)
                    continue

                if csv_file is None:
                    RECORDINGS_DIR.mkdir(parents=True, exist_ok=True)
                    csv_path = RECORDINGS_DIR / f"{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
                    csv_file = csv_path.open("w", newline="")
                    writer = csv.writer(csv_file)
                    locked_tag = tag
                    writer.writerow(csv_header(tag))
                    print(f"Locked {tag} | shape={arr.shape} | min={arr.min()} | max={arr.max()}")
                    print(f"Saving to {csv_path}")

                if tag == locked_tag:
                    ts = datetime.now().isoformat(timespec="milliseconds")
                    write_frame(writer, frame_idx, ts, tag, arr)
                    csv_file.flush()
                    frame_idx += 1

                rd = np.fft.fftshift(to_rd(tag, arr), axes=2)
                mag_db = 20.0 * np.log10(np.maximum(np.abs(rd[0]), 1e-6))
                vmax = float(mag_db.max())
                dphi = np.angle(rd[0] * np.conj(rd[1]))

                im_mag.set_data(mag_db)
                im_mag.set_clim(vmax - 45.0, vmax)
                im_phi.set_data(np.where(mag_db > vmax - 25.0, dphi, np.nan))
                ax_mag.set_title(f"{tag} — RX2 Magnitude")
                ax_phi.set_title(f"{tag} — Phase Diff (top 25 dB)")
                fig.canvas.draw_idle()
                plt.pause(0.01)
    except KeyboardInterrupt:
        pass
    finally:
        if csv_file is not None:
            csv_file.close()
            print(f"Saved {frame_idx} frames to {csv_path}")


if __name__ == "__main__":
    main()