"""R1B front battery tray candidate. Dimensions in mm in the vehicle STEP frame.

The object named battery is a clearance gauge, not a representation of the leads.
Use make(base) for the two moving solids and add_retention_holes(base, m6) for
the stationary ring. base is the unmodified hardware/scripts/build.py module.
"""
from math import sqrt

GAUGE_LWH = (80.0, 40.0, 40.0)
SOURCES = {
    "funfly_original": (74, 35, 45),
    "gens_tattu_us": (75, 38, 38),
    "grepow_cn": (77, 38, 38.5),
    "grepow_intl": (78, 39, 39),
    "us_high_limit": GAUGE_LWH,
}
STATIONS = (-60.0, 60.0)
FASTENER_Z = 241.0
TRAVEL = 135.0


def pack(base, lwh=GAUGE_LWH, center_x=74.2, z=225.0):
    """Length along Y. The measured pack must include its wrap and hard protrusions."""
    length, width, height = lwh
    return base.box(center_x - width / 2, -length / 2, z, width, length, height)


def _ear(base, sign):
    outline = [(43.3, 219.6), (51, 219.6), (68, 236.6), (68, 246),
               (66, 248), (43.3, 248)]
    return base.prism([(90, sign * y, z) for y, z in outline], (7.2, 0, 0))


def _bore(base, y):
    return base.cylinder((80, y, FASTENER_Z), base.X, 1.9, 19)


def make(base):
    """Return (one-piece M7, upper-limit pack gauge). Install ONE pack at a time."""
    b = base.box
    # Move the rear forward 1 mm to clear M5. In each original Z=219.3..222.7
    # channel rises from 0.2 to 0.4 per face when centred.
    pieces = [
        b(51.2, -43.5, 219.6, 44, 87, 3.4),
        b(51.2, -41.5, 223, 2, 83, 12),
        b(95.2, -43.5, 219.6, 3, 87, 28.4),
        # Two open upper corners for inspecting the leads, no blind threading.
        b(95.2, -13, 248, 3, 26, 19),
    ]
    for s in (-1, 1):
        pieces.append(b(51.5, -47.4 if s < 0 else 43.5, 219.7, 37.9, 3.9, 2.6))
        for x, dx in ((51.2, 9.3), (87, 8.2)):
            pieces.append(b(x, -43.5 if s < 0 else 40.9, 223, dx, 2.6, 4))
        pieces.append(_ear(base, s))
    # A 20 mm strap under an unrecessed floor would catch the M6 hatch sill.
    # Leave 2 mm of material above the underside recess and round the slot ends.
    tools = [b(63.5, -41.8, 218.6, 21.5, 83.6, 2.4)]
    for s in (-1, 1):
        yc = s * 41.8
        tools.append(base.fuse(
            b(63.5, yc - 1, 218.6, 21.5, 2, 5.4),
            *(base.cylinder((x, yc, 218.6), base.Z, 1, 5.4) for x in (63.5, 85)),
        ))
    tools.extend(_bore(base, y) for y in STATIONS)
    return base.cut(base.fuse(*pieces), *tools), pack(base)


def add_retention_holes(base, frame_shape):
    """Add two captive-nut seats to the inside of the M6 front wall and bore Ø3.8.

    Slide each nut into its anti-rotation pocket from above before closing the
    cabin. Secure the open mouth before use. No cuts to the M6 guide channels.
    """
    for y in STATIONS:
        boss = base.box(81, y - 6, 235, 6, 12, 12)
        half = 2.95  # 5.9 across flats, a provisional 0.2 per side for AF5.5
        r = 2 * half / sqrt(3)
        outline = [(-half, 7), (-half, -r / 2), (0, -r), (half, -r / 2), (half, 7)]
        pocket = base.prism([(82.7, y + dy, FASTENER_Z + dz)
                             for dy, dz in outline], (4.3, 0, 0))
        frame_shape = base.cut(base.fuse(frame_shape, boss), _bore(base, y), pocket)
    return frame_shape


def retention_parts(base):
    """Return [(name, shape)] for the two installed M3 sets, excluding threads."""
    parts = []
    for y in STATIONS:
        s = "Y+" if y > 0 else "Y-"
        shaft = base.cylinder((81.7, y, FASTENER_Z), base.X, 1.5, 16)
        washer = base.ring((97.2, y, FASTENER_Z), base.X, 3.5, 1.65, .5)
        head = base.cylinder((97.7, y, FASTENER_Z), base.X, 2.75, 3)
        half = 2.75
        radius = 2 * half / sqrt(3)
        profile = [(0, -radius), (half, -radius / 2), (half, radius / 2),
                   (0, radius), (-half, radius / 2), (-half, -radius / 2)]
        nut = base.cut(base.prism([(83, y + dy, FASTENER_Z + dz)
                                   for dy, dz in profile], (4, 0, 0)), shaft)
        parts.append((f"M7_{s} M3x16 + washer + locknut",
                      base.compound([base.fuse(shaft, head), washer, nut])))
    return parts


def trim_parts(base):
    """Pad and strap fit gauges, including a doubled layer over the pack."""
    b = base.box
    pad = b(54.2, -40, 223, 40, 80, 2)
    web = base.fuse(
        b(64.2, -42.3, 220, 20, 84.6, 1),
        b(64.2, -42.3, 221, 20, 1, 45),
        b(64.2, 41.3, 221, 20, 1, 45),
        b(64.2, -41.3, 265, 20, 82.6, 1),
        b(64.2, -12, 266, 20, 24, 1),
    )
    return [("M7 pad 2 mm", pad), ("M7 strap 20 x 1 mm fit gauge", web)]
