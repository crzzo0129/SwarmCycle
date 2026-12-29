#!/usr/bin/env python3
"""Read-only Raspberry Pi 5 cooling log. CSV goes to stdout, diagnostics to stderr."""

import argparse
import csv
import re
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

LIMIT_C = 75.0  # MAG4 bench target, not the Pi's hardware trip point.
FLAGS = ("undervoltage", "frequency_cap", "throttling", "soft_temperature_limit")


def firmware(command, pattern):
    result = subprocess.run(
        ["vcgencmd", command], capture_output=True, text=True, timeout=3, check=True
    )
    match = re.fullmatch(pattern, result.stdout.strip())
    if not match:
        raise ValueError(f"vcgencmd {command} 返回异常 {result.stdout.strip()!r}")
    return match.group(1)


def fan_speed(root=Path("/sys/class/hwmon")):
    """An empty field means unavailable or ambiguous. Zero means a stopped fan."""
    try:
        sensors = [
            path for path in root.glob("hwmon*/fan1_input")
            if (path.parent / "name").read_text().strip() in {"pwmfan", "pwm-fan"}
        ]
        if len(sensors) == 1:
            rpm = int(sensors[0].read_text())
            if rpm >= 0:
                return rpm
    except (OSError, ValueError):
        pass
    return None


def sample():
    temp = float(firmware("measure_temp", r"temp=(-?\d+(?:\.\d+)?)'?C"))
    mask = int(firmware("get_throttled", r"throttled=(0x[0-9a-fA-F]+)"), 16)
    return temp, mask, fan_speed()


def monitor(seconds, interval):
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["utc", "elapsed_s", "soc_c", "fan_rpm", "throttled", "events"])
    start = time.monotonic()
    baseline = peak = stopped_since = None
    missing_rpm = spun = False
    while True:
        tick = time.monotonic()
        stamp = datetime.now(timezone.utc).isoformat(timespec="seconds")
        temp, mask, rpm = sample()
        elapsed = tick - start
        if baseline is None:
            baseline = mask >> 16
            if baseline:
                print("开测前已有历史状态位。先查原因，清洁启动后复测。", file=sys.stderr)
        peak = temp if peak is None else max(peak, temp)
        missing_rpm |= rpm is None
        spun |= bool(rpm)
        current = mask & 0xF
        new = (mask >> 16) & ~baseline
        events = [flag for i, flag in enumerate(FLAGS) if current & (1 << i)]
        events += ["new_" + flag for i, flag in enumerate(FLAGS) if new & (1 << i)]
        if mask & ~0xF000F:
            events.append("unknown_firmware_flags")
        if rpm == 0 and temp >= 60:
            if stopped_since is None:
                stopped_since = tick
            elif tick - stopped_since >= 10:
                events.append("fan_stopped_when_hot")
        else:
            stopped_since = None
        if temp >= LIMIT_C:
            events.append("temperature_limit")
        writer.writerow([stamp, f"{elapsed:.2f}", temp, rpm, hex(mask), "|".join(events)])
        sys.stdout.flush()
        if events:
            print(f"请停止负载并检查，读数 {temp:.1f} °C，事件 {', '.join(events)}。"
                  "本工具不会切断电源。", file=sys.stderr)
            return 1
        if elapsed >= seconds:
            break
        delay = min(start + seconds, tick + interval) - time.monotonic()
        if delay > 0:
            time.sleep(delay)
    print(f"记录 {elapsed:.1f} 秒，SoC 峰值 {peak:.1f} °C。", file=sys.stderr)
    if missing_rpm:
        print("风扇转速记录不完整，请另行确认实物运转。", file=sys.stderr)
    elif not spun:
        print("未观测到风扇转动。低温停转可正常，需在实际负载下验证。", file=sys.stderr)
    if baseline or missing_rpm or not spun:
        return 2
    print("采样期间未触发阈值。另核对测时、温度趋势、线圈及接插件温升。", file=sys.stderr)
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", default=1800, type=int, help="记录时长，默认 1800 秒")
    parser.add_argument("--interval", default=5, type=int, help="采样间隔，默认 5 秒")
    args = parser.parse_args()
    if args.seconds < 1 or not 1 <= args.interval <= 30:
        parser.error("时长须为正整数，间隔须为 1 至 30 秒")
    try:
        return monitor(args.seconds, args.interval)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        print(f"未能完成采样，请在树莓派上检查 vcgencmd 和权限。{exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        print("采样中断，现有记录已保留。", file=sys.stderr)
        return 130


if __name__ == "__main__":
    sys.exit(main())
