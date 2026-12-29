#!/usr/bin/env python3
"""MAG4 Rev E bench check for a dedicated Pi 5 SPI0/CE0 and GPIO17.

Leave J6 and motor supplies disconnected. By default only WHO_AM_I is read.
--samples resets and configures an idle ICM-42605, then powers its axes off.
For bench diagnosis only. See TDK DS-000292 rev. 1.7.
"""

import argparse
import math
import statistics
import struct
import time
from itertools import pairwise
from pathlib import Path

EXPECTED_WHO_AM_I = 0x42  # ICM-42605, bank 0, register 0x75


def read(spi, reg, length=1):
    # Command and data must share one active-low CS interval.
    reply = spi.xfer2([0x80 | reg] + [0] * length)
    if len(reply) != length + 1:
        raise RuntimeError(f"Short SPI read at register 0x{reg:02x}")
    return bytes(reply[1:])


def write(spi, reg, value):
    spi.xfer2([reg, value])


def identify(spi):
    values = [read(spi, 0x75)[0] for _ in range(3)]
    if values != [EXPECTED_WHO_AM_I] * 3:
        raise RuntimeError(
            f"WHO_AM_I expected 0x{EXPECTED_WHO_AM_I:02X} for ICM-42605, got {bytes(values).hex(' ')}. "
            "Check U5, SPI0, CE0 and power."
        )


def set_bits(spi, reg, mask, bits):
    value = (read(spi, reg)[0] & ~mask) | bits
    write(spi, reg, value)
    if read(spi, reg)[0] & mask != bits:
        raise RuntimeError(f"Register 0x{reg:02x} readback mismatch")


def configure(spi):
    write(spi, 0x11, 0x01)  # DEVICE_CONFIG, soft reset
    time.sleep(0.010)
    identify(spi)
    write(spi, 0x76, 1)
    try:
        set_bits(spi, 0x7B, 0x06, 0x02)  # Pin 9 = FSYNC input, tied to ground
    finally:
        write(spi, 0x76, 0)
    set_bits(spi, 0x4C, 0x13, 0x13)  # Big-endian sensor data, disable I2C
    set_bits(spi, 0x65, 0x7F, 0)  # No reset-done event on INT1
    set_bits(spi, 0x14, 0x3F, 0x03)  # INT1 active high, push-pull, pulse
    set_bits(spi, 0x64, 0x70, 0)  # 100 us pulse at 1 kHz, INT_ASYNC_RESET = 0
    set_bits(spi, 0x4F, 0xEF, 0x46)  # Gyro 500 dps, 1 kHz
    set_bits(spi, 0x50, 0xEF, 0x46)  # Accel 4 g, 1 kHz
    set_bits(spi, 0x51, 0x0C, 0x04)  # Second-order gyro UI filter
    set_bits(spi, 0x53, 0x18, 0x08)  # Second-order accel UI filter
    set_bits(spi, 0x52, 0xFF, 0x11)  # UI bandwidth field 1 for both sensors
    write(spi, 0x4E, 0x0F)  # Low-noise mode for both sensors
    time.sleep(0.060)
    read(spi, 0x2D)  # Drop stale status before listening for edges


def request_int1(chip_path):
    import gpiod
    from gpiod.line import Clock, Direction, Edge

    # The RP1 gpiochip number differs across Pi 5 kernels.
    paths = [Path(chip_path)] if chip_path else sorted(Path("/dev").glob("gpiochip*"))
    for path in paths:
        with gpiod.Chip(str(path)) as chip:
            if "rp1" not in chip.get_info().label.lower():
                continue
            try:
                offset = chip.line_offset_from_id("GPIO17")
            except ValueError:
                continue
            if chip.get_line_info(offset).name != "GPIO17":
                continue
            settings = gpiod.LineSettings(
                direction=Direction.INPUT, edge_detection=Edge.RISING, event_clock=Clock.MONOTONIC
            )
            return chip.request_lines(
                config={offset: settings}, consumer="mag4-reve-int1", event_buffer_size=128
            )
    raise RuntimeError("RP1 GPIO17 not found. Check gpioinfo, permissions and --chip.")


def capture(spi, irq, count):
    stamps, latency = [], []
    missing = skipped = previous = saturated = 0
    # The line was claimed before reset. Ignore the reset and pin-mode transitions.
    for _ in range(4):
        if not irq.wait_edge_events(timeout=0.0):
            break
        previous = irq.read_edge_events()[-1].line_seqno
    else:
        raise RuntimeError("GPIO17 is active before INT1 routing. Check for another driver.")
    set_bits(spi, 0x65, 0x7F, 0x08)  # UI_DRDY_INT1_EN
    for _ in range(count):
        if not irq.wait_edge_events(timeout=0.5):
            raise RuntimeError("No INT1 rising edge. Check J1 pin 11, U5 pin 4 and GPIO17.")
        events = irq.read_edge_events()
        # Old samples cannot be reconstructed from queued interrupts without FIFO.
        event = events[-1]
        for edge in events:
            if edge.line_seqno <= previous:
                raise RuntimeError("Non-increasing GPIO event sequence")
            missing += edge.line_seqno - previous - 1
            previous = edge.line_seqno
        skipped += len(events) - 1
        stamps.append(event.timestamp_ns)
        frame = read(spi, 0x1F, 12)
        latency.append((time.monotonic_ns() - event.timestamp_ns) / 1000)
        values = struct.unpack(">6h", frame)
        if -32768 in values or frame in (bytes(12), b"\xff" * 12):
            raise RuntimeError("Invalid six-axis data. Check power, wiring and SPI clock.")
        saturated += int(any(abs(value) >= 32767 for value in values))
    if min(latency) < 0 or any(a >= b for a, b in pairwise(stamps)):
        raise RuntimeError("Invalid GPIO timestamps")
    # Exclude extra edges in the first batch, which precede stamps[0].
    hz = (count - 1) * 1e9 / (stamps[-1] - stamps[0])
    late = sum(age >= 1000 for age in latency)
    long_gaps = sum(b - a >= 1_500_000 for a, b in pairwise(stamps))
    acc = tuple(round(v / 8192, 4) for v in values[:3])
    gyro = tuple(round(v / 65.5, 3) for v in values[3:])
    print(f"INT1 effective read rate {hz:.1f} Hz, reads {count}, queued edges skipped {skipped}, sequence gaps {missing}")
    print(f"Last sensor XYZ    acceleration {acc} g    angular rate {gyro} deg/s")
    p99 = sorted(latency)[math.ceil(0.99 * count) - 1]
    print(f"Latest edge to read completion (us)    median {statistics.median(latency):.1f}    p99 {p99:.1f}")
    print(f"Max {max(latency):.1f} us, age >= 1 ms {late}, intervals >= 1.5 ms {long_gaps}, "
          f"full-scale frames {saturated}")
    if skipped or missing or late or long_gaps or saturated or not 900 <= hz <= 1100:
        raise RuntimeError("Timing outside bench target. Check the interrupt stream and host load.")


def run(spi, samples, speed, chip):
    spi.mode = 0
    spi.bits_per_word = 8
    spi.max_speed_hz = 1_000_000
    identify(spi)
    print(f"WHO_AM_I = 0x{EXPECTED_WHO_AM_I:02X} at 1 MHz (ICM-42605)")
    if not samples:
        return
    if read(spi, 0x4E)[0] & 0x0F:
        raise RuntimeError("IMU is already active. Stop any other driver and power cycle the bench setup.")
    # Claim the input before making changes. Do not configure any actuator GPIO.
    with request_int1(chip) as irq:
        try:
            configure(spi)
            spi.max_speed_hz = speed
            identify(spi)
            print(f"Requested sampling bus speed {speed} Hz")
            capture(spi, irq, samples)
        finally:
            # Respect 45 ms minimum gyro on-time even after an interrupted start.
            time.sleep(0.050)
            spi.max_speed_hz = 1_000_000
            write(spi, 0x76, 0)
            write(spi, 0x65, 0)
            write(spi, 0x4E, 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--samples", type=int, default=0, help="0 for ID only, 100..10000 for INT1 test")
    parser.add_argument("--mhz", type=int, choices=(1, 2, 4, 8), default=8, help="data clock after ID check")
    parser.add_argument("--chip", help="RP1 gpiochip path, e.g. /dev/gpiochip0. Auto-detect by default.")
    args = parser.parse_args()
    if args.samples and not 100 <= args.samples <= 10000:
        parser.error("--samples must be 0 or 100..10000")
    import spidev

    spi = spidev.SpiDev()
    spi.open(0, 0)
    try:
        run(spi, args.samples, args.mhz * 1_000_000, args.chip)
    finally:
        spi.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ImportError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
