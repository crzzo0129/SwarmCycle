"""R1B wheel fit envelopes, mm and g. No project files are changed on import.

Use make(base) after loading hardware/scripts/build.py. All returned components
rotate with the wheel. Keys, contact faces, aliases and masses are fit proposals.
See README.md for the distinction between catalogue data and assumed geometry.
"""

from dataclasses import dataclass
import math
if __package__:
    from .crown import Crown, tire
else:
    from crown import Crown, tire


REPLACE = frozenset({
    "Ø175 × 50 圆冠橡胶胎 · 样轮外形占位", "铝轮毂传扭结构 · 旧轴系占位",
    "滚动轮黄色相位标记", "Ø12 贯通轮轴", "轮毂传扭键", "轮轴定位隔套",
})


@dataclass(frozen=True)
class Fit:
    # Candidate 152 mm WHEELTEC. Actual order bore is unreadable.
    diameter: float = 152.0
    width: float = 46.0
    projection: float = 5.9
    # Static loaded radius sets docking height. Rollout sets odometry.
    loaded_radius: float | None = None
    rollout_per_rev: float | None = None
    # Axial end faces relative to the tread centre, not the tyre sidewall gap.
    seat_minus: float = 23.0  # assumed until measured
    seat_plus_B: float = 20.0  # proposed flat keyed replacement flange
    wheel_g: float = 830.0
    crown_radius: float = 50.0
    shoulder_radius: float = 7.0

    def profile(self):
        return Crown(self.diameter, self.width, self.crown_radius, self.shoulder_radius)

    def seats(self, route):
        if route not in ("A", "B"):
            raise ValueError("Choose route A or B")
        return self.seat_minus, self.width / 2 + self.projection if route == "A" else self.seat_plus_B

    def validate(self):
        if any(type(v) not in (float, int) or not math.isfinite(v) or v <= 0
               for k, v in vars(self).items() if v is not None or k not in ("loaded_radius", "rollout_per_rev")):
            raise ValueError("Measurements must be finite and positive")
        if self.loaded_radius is not None and self.loaded_radius > self.diameter / 2:
            raise ValueError("Loaded radius cannot exceed free radius")
        if self.diameter <= 120 or self.width <= 14 or self.seat_minus <= 3 or self.seat_plus_B <= 10:
            raise ValueError("Dimensions outside this wheel family's envelope")
        self.profile()


def make(base, route="A", fit=Fit()):
    """Return [(name, shape, mass_g), ...] for replacement of REPLACE records.

    The two routes end in a 12 mm through interface. An incompatible stock
    coupling cannot be kept on this shaft. B replaces only the wheel coupling.
    """
    fit.validate()
    minus, plus = fit.seats(route)
    z = base.WHEEL_Z
    half = fit.width / 2
    if max(half, minus) >= 29 or max(half, plus) >= 41:
        raise ValueError("No axial room on stock 11 mm pulley / bearing stack")

    def ring(start, end, outer, inner):
        return base.ring((0, start, z), base.Y, outer, inner, end - start)

    def holes():
        # Two interleaved triples, NEVER six holes on one bolt circle.
        return [hole for pcd, clock in ((47.5, math.pi / 2), (45.0, math.pi / 6))
                for hole in base.bolt_circle((0, -3, z), base.Y, pcd, 3, 2.6, 11, clock)]

    # check.py independently tests the maximum cylindrical keep-out.
    profile = fit.profile()
    tyre = tire(base, profile)
    rim = base.fuse(ring(-half + 1, half - 1, profile.rim_radius, 50), ring(-2, 2, 50, 6.25),
                    ring(-minus, -2, 12.5, 6.25))
    rim = base.cut(rim, *holes())
    flange = base.fuse(ring(2, 7, 29, 6), ring(7, plus, 15, 6))
    flange = base.cut(flange, *holes(), base.box(-2, 1, z, 4, plus, 7.8))
    key_len = min(16.0, plus - 6)
    key = base.box(-2, 4, z + 3.5, 4, key_len, 4)
    old_key = base.box(-2, -38.5, z + 3.5, 4, 8, 4)
    shaft = base.cut(base.cylinder((0, -65, z), base.Y, 6, 130), old_key, key)
    # 830 g is the provisional total for the catalogued wheel. Keep tyre and
    # steel web together to avoid asserting an unmeasured mass distribution.
    body = base.compound([tyre, rim])
    hub_mass = 69.6 if route == "A" else base.volume(flange) * .00270
    if fit.wheel_g <= 69.6:
        raise ValueError("Invalid wheel mass")
    parts = [
        (f"WHEELTEC Ø{fit.diameter:g}×{fit.width:g} 圆冠蜂窝轮 R{fit.crown_radius:g} 含轮辋 · 试配", body, fit.wheel_g - 69.6),
        (("原装抱紧联轴器" if route == "A" else "替换短法兰") + " · 假定通孔Ø12", flange, hub_mass),
        ("Ø12 贯通轮轴 · 双槽试配", shaft, base.volume(shaft) * .00785),
        (f"轮毂传扭键 · 长{key_len:g}待核", key, base.volume(key) * .00785),
    ]
    for title, start, end in (("左内圈", -41, -40), ("带轮至轮毂", -29, -minus),
                              ("轮毂至右内圈", plus, 41)):
        spacer = ring(start, end, 8, 6)
        parts.append((f"{title}隔套 L{end-start:g} · 试配", spacer, base.volume(spacer) * .00270))
    return parts
