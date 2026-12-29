"""Offline review of the published MAG4 Rev D. Python 3.10+, no GPIO or writes."""
import contextlib
import hashlib
import importlib.util
import io
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
D = ROOT / "hardware/electronics/mag4/rev-d"


def phase(offset, initial, duration, tau):
    """Integrals of i and i² for i(t)=offset+(initial-offset)*exp(-t/tau)."""
    diff = initial - offset
    a = -math.expm1(-duration / tau)
    b = -math.expm1(-2 * duration / tau)
    return (offset * duration + diff * tau * a,
            offset**2 * duration + 2 * offset * diff * tau * a + diff**2 * tau * b / 2)


def coil(vin=24.0, ohm=160.0, mh=100.0, duty=0.45, hz=500.0):
    """One coil in periodic equilibrium. Fixed diode drops. No force or heat-flow model."""
    if not (vin > 0.35 and ohm > 0 and mh > 0 and 0 <= duty <= 1 and hz > 0):
        raise ValueError("Parameters outside the RL model")
    # Approximate drops and MOS on-resistance, not guaranteed limits.
    vm, vf, ron = vin - 0.35, 0.30, 0.10
    on, off = duty / hz, (1 - duty) / hz
    ta, tb = mh / 1000 / (ohm + ron), mh / 1000 / ohm
    dc, k = vm / (ohm + ron), vf / ohm
    a, b = math.exp(-on / ta), math.exp(-off / tb)
    lo = max(0, (b * dc * (1 - a) - k * (1 - b)) / (1 - a * b))
    hi = dc + (lo - dc) * a
    free = min(off, tb * math.log1p(hi / k))
    q1, s1 = phase(dc, lo, on, ta)
    q2, s2 = phase(-k, hi, free, tb)
    # Validate charge, zero-current clipping, periodicity and power balance.
    assert abs(lo - max(0, (hi + k) * b - k)) < 1e-10
    assert abs(vm * q1 - ohm * (s1 + s2) - ron * s1 - vf * q2) < 1e-11
    assert -1e-12 <= lo <= hi + 1e-12 <= dc + 2e-12
    assert lo - 1e-9 <= (q1 + q2) * hz <= math.sqrt(max(0, (s1 + s2) * hz)) + 1e-9 <= hi + 2e-9
    return dict(min_mA=lo * 1000, max_mA=hi * 1000, mean_mA=(q1 + q2) * hz * 1000,
                rms_mA=math.sqrt(max(0, (s1 + s2) * hz)) * 1000,
                input_mA=q1 * hz * 1000, copper_W=ohm * (s1 + s2) * hz,
                dc_to_ten_percent_ms=1000 * tb * math.log((dc + k) / (0.1 * dc + k)))


def check_inputs():
    lines = (D / "SHA256SUMS.txt").read_text(encoding="utf-8-sig").splitlines()
    for row in lines:
        sha, name = row.split(maxsplit=1)
        assert hashlib.sha256((D / name).read_bytes()).hexdigest() == sha, name
    print(f"{len(lines)} published checksums matched.")


def diagnostic(mode):
    """Replay synthetic edge/read timing on the released capture() function."""
    spec = importlib.util.spec_from_file_location("review_imu", D / "bringup/imu_spi.py")
    module = importlib.util.module_from_spec(spec)
    with patch.object(sys, "dont_write_bytecode", True):
        spec.loader.exec_module(module)

    class Line:
        seq = 0

        def wait_edge_events(self, timeout):
            return timeout > 0

        def read_edge_events(self):
            n = 12 if mode == "batch" and not self.seq else 1
            first = self.seq + 1
            self.seq += n
            return [SimpleNamespace(timestamp_ns=i * 1_000_000, line_seqno=i)
                    for i in range(first, self.seq + 1)]

    irq = Line()

    def clock():
        us = 63
        if mode == "late":
            if irq.seq in (10, 60):
                us = 1200
            elif irq.seq in (11, 61):
                us = 350  # read the following queued event after the late read
        return irq.seq * 1_000_000 + us * 1000

    payload = struct.pack(">6h", 32767 if mode == "clip" else 8192, 0, 0, 2, -1, 1)
    log = io.StringIO()
    passed = True
    with patch.object(module, "set_bits"), patch.object(module, "read", return_value=payload), \
            patch.object(module.time, "monotonic_ns", side_effect=clock), contextlib.redirect_stdout(log):
        try:
            module.capture(None, irq, 100)
        except RuntimeError as exc:
            print(str(exc))
            passed = False
    assert passed == (mode != "batch")
    assert {"normal": "p99 63.0", "late": "p99 1200.0", "batch": "1111.1 Hz",
            "clip": "3.9999"}[mode] in log.getvalue()
    print(mode, "accepted" if passed else "rejected", log.getvalue().strip(), sep="\n")


if __name__ == "__main__":
    check_inputs()
    cases = 0
    for volts in (21, 22.2, 24, 25.2):
        for resistance in (120, 160, 200, 240):
            for inductance in (10, 20, 100, 500, 1000):
                for duty_pct in (0, 1, 25, 45, 70, 99, 100):
                    coil(volts, resistance, inductance, duty_pct / 100)
                    cases += 1
    print(f"{cases} sets of model invariants passed.")
    for vin in (21, 22.2, 24, 25.2):
        result = coil(vin, duty=1)
        print(f"J6 {vin:4.1f} V, one coil: {result['mean_mA']:.2f} mA, {result['copper_W']:.3f} W,"
              f" four: {4 * result['copper_W']:.3f} W")
    for mh in (20, 100, 500):
        print(mh, "mH", {k: round(v, 4) for k, v in coil(mh=mh).items()})
    for case in ("normal", "late", "batch", "clip"):
        diagnostic(case)
