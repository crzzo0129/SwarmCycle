"""Offline regression tests. Only Python's standard library is required."""
import contextlib
import io
import struct
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import imu_spi as imu


class Spi:
    def __init__(self, case):
        self.case = case
        self.regs = {(0, 0x75): {"id": 0, "old": 0x47}.get(case, 0x42), (0, 0x4E): 15 if case == "busy" else 0}
        self.id_reads = 0
        self.bank = self.frames = 0
        self.writes = []

    def xfer2(self, packet):
        assert self.bits_per_word == 8 and self.mode == 0
        r = packet[0] & 0x7F
        if r == 0x1F:
            assert self.bank == 0 and packet == [0x9F] + [0] * 12
            assert self.regs[1, 0x7B] == 0x22 and self.regs[0, 0x14] == 3 and self.regs[0, 0x65] == 8
            assert self.regs[0, 0x4C] == 0x33 and self.regs[0, 0x52] == 0x11
            assert self.regs[0, 0x51] == 0x16 and self.regs[0, 0x53] == 0x0D
            assert self.regs[0, 0x64] == 0 and self.regs[0, 0x4F] == self.regs[0, 0x50] == 0x46
            assert self.regs[0, 0x4E] == 15 and self.max_speed_hz == 8_000_000
            self.frames += 1
            if self.case == "blank":
                return [0] * 13
            if self.case == "short":
                return [0] * 11
            return [0] + list(struct.pack(">6h", 32767 if self.case == "clip" else 8192, 0, -4096, 655, -655, 131))
        assert len(packet) == 2
        if packet[0] & 0x80:
            if r == 0x75:
                self.id_reads += 1
                if self.case == "unstable" and self.id_reads == 2:
                    return [0, 0xff]
            return [0, self.regs.get((self.bank, r), 0)]
        if r == 0x76:
            self.bank = packet[1]
        if r == 0x11:
            self.regs[1, 0x7B] = 0x20
            self.regs.update({(0, 0x64): 16, (0, 0x65): 16, (0, 0x51): 0x16, (0, 0x53): 13, (0, 0x4C): 0x30})
        self.writes.append((self.bank, r, packet[1]))
        if self.case != "bad-write" or r != 0x14:
            self.regs[self.bank, r] = packet[1]
        return [0, 0]


class Edges:
    def __init__(self, case):
        self.case, self.i = case, 0

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.closed = True

    def wait_edge_events(self, timeout):
        return self.i == 0 if timeout == 0 else self.case != "timeout"

    def edge(self):
        self.i += 1
        if self.case == "gap" and self.i == 10:
            self.i += 2
        stamp = self.i * 1_000_000
        if self.case == "jitter" and self.i == 10:
            stamp -= 600000
        if self.case == "clock" and self.i == 10:
            stamp += 500000
        seq = self.i - int(self.case == "duplicate" and self.i == 10)
        return NS(line_seqno=seq, timestamp_ns=stamp)

    def read_edge_events(self):
        if self.case == "backlog" and self.i == 4:
            return [self.edge(), self.edge()]
        return [self.edge()]


class ImuCheck(unittest.TestCase):
    def scenario(self, case, expected=None):
        spi, irq, out = Spi(case), Edges(case), io.StringIO()

        def stamp():
            return irq.i * 1_000_000 + (1_003_000 if case == "late" and irq.i == 30 else 63000)

        with patch.object(imu, "request_int1", return_value=irq) as req, patch.object(imu.time, "sleep"), \
                patch.object(imu.time, "monotonic_ns", side_effect=stamp), contextlib.redirect_stdout(out):
            with (self.assertRaisesRegex(RuntimeError, expected) if expected else contextlib.nullcontext()):
                imu.run(spi, 0 if case == "read" else 100, 8_000_000, None)
        if case in ("read", "busy", "id", "old", "unstable"):
            self.assertFalse(spi.writes or req.called)
            self.assertEqual(spi.id_reads, 3)
        else:
            self.assertTrue(irq.closed)
            self.assertEqual((spi.bank, spi.regs[0, 0x4E], spi.regs[0, 0x65]), (0, 0, 0))
        if case in ("read", "normal"):
            self.assertIn("WHO_AM_I = 0x42 at 1 MHz (ICM-42605)", out.getvalue())
        if case == "normal":
            self.assertEqual(spi.id_reads, 9)
            self.assertEqual(spi.frames, 100)
            for message in ("(1.0, 0.0, -0.5)", "(10.0, -10.0, 2.0)", "1000.0 Hz", "63.0"):
                self.assertIn(message, out.getvalue())

    def test_id_only(self):
        self.scenario("read")

    def test_reject_old_or_unstable_id_before_writing(self):
        self.scenario("old", "expected 0x42.*47 47 47")
        self.scenario("unstable", "expected 0x42.*42 ff 42")

    def test_normal(self):
        self.scenario("normal")

    def test_rejections(self):
        for case, msg in {"id": "WHO_AM_I expected", "busy": "already active", "bad-write": "readback mismatch",
                          "timeout": "No INT1", "blank": "Invalid six-axis", "short": "Short SPI",
                          "duplicate": "Non-increasing", "clock": "Invalid GPIO"}.items():
            with self.subTest(case=case):
                self.scenario(case, msg)

    def test_dropped_late_or_clipped(self):
        for case in ("backlog", "gap", "clip", "late", "jitter"):
            with self.subTest(case=case):
                self.scenario(case, "Timing outside")


if __name__ == "__main__":
    unittest.main()
