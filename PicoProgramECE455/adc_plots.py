"""Pico 2W ADS1256 plotter. Pairs with PicoProgramECE455.c.

The Pico sends its full capture as raw signed 32-bit little-endian ADC codes.
This program shows the entire signal and a detailed 150–200 ms section.
"""

import array
from concurrent.futures import ThreadPoolExecutor
import sys
import time

import numpy as np
import matplotlib.pyplot as plt
import serial
from serial.tools import list_ports

# ============================================================
# User settings: keep the COM port used in your working script
# ============================================================
PORT = "COM5"
BAUD = 115200  # USB CDC ignores the baud rate but pyserial requires one.
ADC_VREF = 2.08
ADC_PGA = 64.0
ADC_MAX_CODE = 8388607.0
FOCUS_START_MS = 150.0  # Relative to first ADC sample, NOT MOSFET turn-off
FOCUS_END_MS = 200.0
MAX_CAPTURE_SAMPLES = 100_000
PACKET_TIMEOUT_S = 20.0


# ============================================================
# Serial connection
# ============================================================
def show_available_ports():
    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports detected.")
    for port in ports:
        print(f"  {port.device}: {port.description}")


def service_plot(fig, delay=0.01):
    """Process window events during serial waits; closing the plot stops acquisition."""
    if not plt.fignum_exists(fig.number):
        raise KeyboardInterrupt
    # Unlike pyplot.pause(), this does not repeatedly call show()/raise the
    # Tk window while the user interacts with another window.
    fig.canvas.start_event_loop(delay)
    if not plt.fignum_exists(fig.number):
        raise KeyboardInterrupt


def open_pico_serial(fig):
    """Retry after reboot, unplug/replug, or another program releases COM port."""
    last_message = None
    while True:
        try:
            connection = serial.Serial(PORT, BAUD, timeout=0.05)
            # Hold an entire capture even while Tk draws or the terminal prints.
            if sys.platform == "win32":
                connection.set_buffer_size(rx_size=1024 * 1024)
            connection.reset_input_buffer()
            print(f"Connected to Pico on {PORT}.")
            return connection
        except (serial.SerialException, OSError) as exc:
            if str(exc) != last_message:
                print(f"Unable to open {PORT}: {exc}")
                print("Close VS Code's serial monitor if it is using the port.")
                show_available_ports()
                last_message = str(exc)
            service_plot(fig, 2.0)


# ============================================================
# Binary waveform protocol
# ============================================================
def read_exactly(connection, byte_count):
    """Return exactly N bytes (binary can contain newlines/zeroes)."""
    data = bytearray()
    last_progress = time.monotonic()
    while len(data) < byte_count:
        block = connection.read(min(8192, byte_count - len(data)))
        if block:
            data.extend(block)
            last_progress = time.monotonic()
        elif time.monotonic() - last_progress > PACKET_TIMEOUT_S:
            raise TimeoutError(
                f"Incomplete capture: received {len(data)} / {byte_count} bytes"
            )
    return bytes(data)


def read_capture(connection, byte_count, acknowledged=False):
    """Read on a worker thread so GUI rendering cannot stall USB reception."""
    payload = bytearray()
    while len(payload) < byte_count:
        chunk_size = min(1024, byte_count - len(payload)) if acknowledged else byte_count
        payload.extend(read_exactly(connection, chunk_size))
        if acknowledged:
            connection.write(b"\x06")
            connection.flush()
    ending = bytearray()
    deadline = time.monotonic() + PACKET_TIMEOUT_S
    while not ending.endswith(b"\n"):
        block = connection.read(1)
        if block:
            ending.extend(block)
        if len(ending) > 64 or time.monotonic() > deadline:
            raise TimeoutError(f"Missing DATA_END after binary payload: {bytes(ending)!r}")
    if ending.strip() != b"DATA_END":
        raise TimeoutError(f"Missing DATA_END after binary payload: {bytes(ending)!r}")
    return payload


def receive_capture(connection, byte_count, fig, acknowledged=False):
    worker = ThreadPoolExecutor(max_workers=1)
    pending = worker.submit(read_capture, connection, byte_count, acknowledged)
    try:
        while not pending.done():
            service_plot(fig, 0.01)
        return pending.result()
    finally:
        if not pending.done():
            connection.close()
        worker.shutdown(wait=True)


def decode_adc_codes(payload):
    """Decode little-endian signed 32-bit ADC samples into Python integers."""
    if len(payload) % 4:
        raise ValueError("Invalid ADC packet length")
    codes = array.array("i")
    if codes.itemsize != 4:
        raise RuntimeError("This Python runtime has a non-32-bit int array")
    codes.frombytes(payload)
    if sys.byteorder != "little":
        codes.byteswap()
    return codes


def parse_metadata(line):
    parts = line.split(",")
    if len(parts) != 10:
        raise ValueError(f"Expected 9 DATA_META values, got {len(parts)-1}")
    return {
        "captured_samples": int(parts[1]),
        "plot_samples": int(parts[2]),
        "capture_time_ms": float(parts[3]),
        "sample_rate": float(parts[4]),
        "vpp_mv": float(parts[5]),
        "dc_offset_mv": float(parts[6]),
        "zero_crossings": int(parts[7]),
        "frequency_hz": float(parts[8]),
        "bfield_nt": float(parts[9]),
    }


# ============================================================
# Plotting
# ============================================================
def parse_polarization_end(line):
    prefix = "Polarization OFF at "
    if not line.startswith(prefix):
        return None
    try:
        value = float(line[len(prefix):].split(" ms", 1)[0])
    except ValueError:
        return None
    return value if np.isfinite(value) and value >= 0 else None


def measurement_text(metadata, recent_measurements):
    frequency = metadata["frequency_hz"]
    bfield_nt = metadata["bfield_nt"]
    frequency_str = f"{frequency:.5f} Hz" if frequency >= 0 else "N/A"
    field_str = (
        f"{bfield_nt:.3f} nT\n({bfield_nt / 1000.0:.6f} uT)"
        if bfield_nt >= 0 else "N/A"
    )
    lines = [
        f"Captured: {metadata['captured_samples']} samples",
        f"Capture time: {metadata['capture_time_ms']:.3f} ms",
        f"Measured SPS: {metadata['sample_rate']:.2f}",
        f"Measured Vpp: {metadata['vpp_mv']:.3f} mV",
        f"DC offset: {metadata['dc_offset_mv']:+.6f} mV",
        f"Zero crossings: {metadata['zero_crossings']}",
        f"Frequency: {frequency_str}",
        f"Proton field: {field_str}",
        "",
        "Last 5 captures:",
    ]
    end_ms = metadata.get("polarization_end_ms")
    if end_ms is not None:
        lines.insert(0, f"Polarization OFF: {end_ms:.3f} ms")
    for result in recent_measurements[-5:]:
        if result["frequency_hz"] < 0:
            lines.append(f"#{result['capture_number']}: N/A")
        else:
            lines.append(
                f"#{result['capture_number']}: "
                f"{result['frequency_hz']:.5f} Hz\n"
                f"  {result['bfield_nt']:.3f} nT"
            )
    return "\n".join(lines)


def overview_points(times_ms, voltages_mv, max_points=6000):
    """Bound rendering cost while preserving each bin's minimum and maximum."""
    if len(voltages_mv) <= max_points:
        return times_ms, voltages_mv
    width = int(np.ceil(len(voltages_mv) / (max_points // 2)))
    complete = len(voltages_mv) // width * width
    bins = voltages_mv[:complete].reshape(-1, width)
    offsets = np.arange(len(bins)) * width
    indices = np.column_stack((offsets + bins.argmin(axis=1),
                               offsets + bins.argmax(axis=1)))
    indices.sort(axis=1)
    indices = indices.ravel()
    # Keep the incomplete final bin, including the final sample.
    indices = np.concatenate((indices, np.arange(complete, len(voltages_mv))))
    return times_ms[indices], voltages_mv[indices]


def update_graph(fig, axes, codes, metadata, capture_number, history):
    """Reuse existing artists; show full-resolution samples in the zoom."""
    ax_full, ax_zoom = axes
    sample_rate = metadata["sample_rate"]
    if not np.isfinite(sample_rate) or sample_rate <= 0 or not len(codes):
        raise ValueError("Empty waveform or invalid sample rate in DATA_META")
    times_ms = np.arange(len(codes), dtype=float) * (1000.0 / sample_rate)
    mv_per_code = 1000.0 * (2.0 * ADC_VREF) / (ADC_PGA * ADC_MAX_CODE)
    voltages_mv = np.asarray(codes, dtype=float) * mv_per_code

    if not hasattr(fig, "_mag_artists"):
        full_line, = ax_full.plot([], [], linewidth=0.55)
        zoom_line, = ax_zoom.plot([], [], linewidth=1)
        ax_full.axvspan(FOCUS_START_MS, FOCUS_END_MS,
                       alpha=0.15, color="tab:orange")
        for ax in (ax_full, ax_zoom):
            ax.set_ylabel("Voltage (mV)")
            ax.set_xlabel("Time since ADC capture started (ms)")
            ax.grid(True)
        ax_zoom.set_title("Close-up: 150–200 ms after ADC acquisition begins")
        ax_zoom.set_xlim(FOCUS_START_MS, FOCUS_END_MS)
        short_notice = ax_zoom.text(
            0.5, 0.5, "Capture shorter than 150 ms", ha="center", va="center",
            transform=ax_zoom.transAxes, visible=False)
        panel = fig.text(0.705, 0.91, "", ha="left", va="top",
                         family="monospace", fontsize=9.5)
        fig.suptitle("ADS1256 Magnetometer", fontsize=14)
        fig.subplots_adjust(left=0.08, right=0.68, top=0.89,
                            bottom=0.07, hspace=0.68)
        full_off = ax_full.axvline(0, color="tab:red", linestyle="--", linewidth=1.2, visible=False)
        zoom_off = ax_zoom.axvline(0, color="tab:red", linestyle="--", linewidth=1.2, visible=False)
        off_label = ax_full.text(0, 0.98, "", transform=ax_full.get_xaxis_transform(),
            ha="left", va="top", fontsize=8, color="tab:red", visible=False,
            bbox=dict(facecolor="white", alpha=0.85, edgecolor="none", pad=2))
        fig._mag_polarization_artists = full_off, zoom_off, off_label
        fig._mag_artists = full_line, zoom_line, short_notice, panel

    full_line, zoom_line, short_notice, panel = fig._mag_artists
    full_line.set_data(*overview_points(times_ms, voltages_mv))
    ax_full.set_title(f"Complete waveform — Capture {capture_number}")
    ax_full.set_xlim(0, max(1.0, times_ms[-1]))
    ax_full.relim()
    ax_full.autoscale_view(scalex=False, scaley=True)

    first = max(0, int(FOCUS_START_MS * sample_rate / 1000.0))
    last = min(len(codes), int(FOCUS_END_MS * sample_rate / 1000.0) + 1)
    zoom_line.set_data(times_ms[first:last], voltages_mv[first:last])
    short_notice.set_visible(first >= last)
    ax_zoom.relim()
    ax_zoom.autoscale_view(scalex=False, scaley=True)
    end_ms = metadata.get("polarization_end_ms")
    full_off, zoom_off, off_label = fig._mag_polarization_artists
    show_off = end_ms is not None and 0 <= end_ms <= times_ms[-1]
    full_off.set_visible(show_off)
    off_label.set_visible(show_off)
    zoom_off.set_visible(show_off and FOCUS_START_MS <= end_ms <= FOCUS_END_MS)
    if show_off:
        full_off.set_xdata([end_ms, end_ms])
        zoom_off.set_xdata([end_ms, end_ms])
        off_label.set_x(end_ms)
        off_label.set_text(f"Polarization OFF\n{end_ms:.3f} ms")
    panel.set_text(measurement_text(metadata, history))
    fig.canvas.draw_idle()


# ============================================================
# Main loop
# ============================================================
def main():
    plt.ion()
    fig, axes = plt.subplots(2, 1, figsize=(14.8, 8.2))
    plt.show(block=False)

    connection = None
    metadata = None
    pending_polarization_end_ms = None
    capture_number = 0
    recent_measurements = []

    print("Waiting for a button-triggered capture...")
    print("The plot shows the entire waveform and the 150–200 ms region.")
    print("Both plots update after each DATA_END. Press Ctrl+C to stop.\n")

    try:
        connection = open_pico_serial(fig)
        while True:
            service_plot(fig)
            try:
                raw_line = connection.readline()
                if not raw_line:
                    continue
                line = raw_line.decode("utf-8", errors="replace").strip()

                if line.startswith("Polarization OFF at "):
                    pending_polarization_end_ms = parse_polarization_end(line)
                    print(f"Pico: {line}")
                    continue
                if line.startswith(("GP28 direct capture:", "ERROR:")):
                    pending_polarization_end_ms = None

                if line.startswith("DATA_META,"):
                    try:
                        new_metadata = parse_metadata(line)
                        n = new_metadata["plot_samples"]
                        if n <= 0 or n > MAX_CAPTURE_SAMPLES:
                            raise ValueError(f"Invalid waveform size: {n}")
                        new_metadata["polarization_end_ms"] = pending_polarization_end_ms
                        pending_polarization_end_ms = None
                        metadata = new_metadata
                        print(f"Capture {capture_number + 1}: expecting {n} full waveform samples")
                    except ValueError as exc:
                        metadata = None
                        print(f"Bad metadata: {exc}")
                    continue

                if line in ("DATA_START_BIN", "DATA_START_BIN_ACK"):
                    if metadata is None:
                        print("Received binary waveform with no valid metadata; reconnecting.")
                        raise TimeoutError("Unframed binary data")
                    # EXACT binary read: never use readline() on sample bytes.
                    raw = receive_capture(
                        connection, metadata["plot_samples"] * 4, fig,
                        acknowledged=(line == "DATA_START_BIN_ACK"),
                    )
                    codes = decode_adc_codes(raw)

                    capture_number += 1
                    recent_measurements.append({
                        "capture_number": capture_number,
                        "frequency_hz": metadata["frequency_hz"],
                        "bfield_nt": metadata["bfield_nt"],
                    })
                    recent_measurements = recent_measurements[-5:]
                    update_graph(fig, axes, codes, metadata, capture_number,
                                 recent_measurements)
                    print(f"Capture {capture_number} complete: {len(codes)} samples")
                    print(measurement_text(metadata, recent_measurements) + "\n")
                    metadata = None
                    continue

                if line == "DATA_START":
                    print("OLD firmware uses CSV data. Flash the matching FULL waveform C file.")
                    metadata = None
                    continue

                if line:
                    print(f"Pico: {line}")

            except (serial.SerialException, OSError, TimeoutError) as exc:
                print(f"Serial connection/packet error: {exc}")
                print("Reopening Pico serial connection...")
                try:
                    connection.close()
                except Exception:
                    pass
                metadata = None
                pending_polarization_end_ms = None
                service_plot(fig, 1.0)
                connection = open_pico_serial(fig)

    except KeyboardInterrupt:
        print("\nStopping waveform plotter...")
    finally:
        if connection is not None:
            connection.close()
        plt.ioff()
        if plt.fignum_exists(fig.number):
            plt.show()


if __name__ == "__main__":
    main()
