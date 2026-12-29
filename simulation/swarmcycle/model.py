"""Runtime paths and configuration of the assembled vehicle. No CAD dependency."""
import hashlib
from pathlib import Path

from simulation.r1b_fit.model import (
    AXES, BELL, BODIES, NORMALS, RATIOS, SPEED_CAP, TORQUE_CAP,
    aggregate, read_json, rigid_bodies, sha256 as file_hash, spin, write_json,
)

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
DEFAULT = "rev_b"  # installed MAG4 controller
PORTS = tuple(NORMALS)
CONFIGS = {DEFAULT: ("B", PORTS)}


def sha256(path):
    path = Path(path)
    if path.suffix in {".csv", ".py", ".xml"}:
        return hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
    return file_hash(path)
