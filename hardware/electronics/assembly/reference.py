"""Optional parametric rebuild using the hardware-history fixtures."""

from archive.hardware.r1b_fit import core as c
from archive.hardware.r1b_fit.battery.verify import printable
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.split.harness import rounded
from archive.hardware.electronics.r1b_layout import layout
from archive.hardware.electronics.r1b_layout.inboard import build as route_data
from archive.hardware.electronics.r1b_layout.measured import build as measured
from archive.hardware.electronics.r1b_layout.ring15.check import clean, valid
from archive.hardware.electronics.r1b_layout.secured import frame, guard
from archive.hardware.electronics.r1b_layout.secured.build import STEP as REF
from archive.hardware.electronics.r1b_layout.secured.drive import BOARD_HOLES, _key
from archive.hardware.electronics.r1b_layout.secured.nut_trial.make_stack import (
    AXES, DROP, cylinder, hexagon, RIM,
)
