"""MF-058. Original sleeve and a larger bore option for an unloaded fit test."""
from __future__ import annotations

import math

from ..export import write
from ..geometry import PIVOT, axis_hits, b, c, digest, report, shape_ok
from .arm import HERE
from .pin import write_round_stl


def build():
    src = HERE / "rear_split.step"
    part = {name.split()[0]: g for name, g in c.leaves(src)}
    original = part.pop("157")
    x, y, z = PIVOT
    axial = (-x, -y, 0.)
    if axis_hits(part["162"], origin=axial, hi=5) != [3.] or axis_hits(
            part["B.arm"], origin=(-x, -y, 5.), hi=5) != [4.]:
        raise ValueError("Check shaft and housing bore")
    folder = HERE / "parts"
    folder.mkdir(exist_ok=True)
    step = folder / "rear-bushing.step"
    write(step, {"MF-058": [("MF-058 · 后座耐磨衬套", original, "bush")]})
    results = {"source_sha256": digest(src), "units": "mm", "use": "unloaded fit only",
               "files": {step.name: digest(step)}, "options": []}
    for bore in (6.10, 6.30):
        sleeve = original
        if bore > 6.10:
            sleeve = c.cut(original, c.cyl((x,y,z-7), b.Z, bore/2, 14.))
        shape_ok(sleeve)
        volume = math.pi * (7.90**2 - bore**2) * 13. / 4
        if abs(c.vol(sleeve)-volume) > .0001:
            raise ValueError("Check sleeve dimensions")
        if axis_hits(sleeve, origin=axial, hi=5) != [bore/2, 3.95]:
            raise ValueError("Unexpected bore profile")
        if any(c.common(sleeve, g) > .00001 for g in part.values()):
            raise ValueError("Sleeve interference")
        gaps = {k: c.distance(sleeve,part[idx]) for k,idx in
                [("shaft","162"),("link","B.arm"),("fork","155")]}
        if gaps != dict(shaft=round((bore-6.)/2, 2), link=.05, fork=.30):
            raise ValueError(f"Recheck fit {gaps}")
        # The STEP keeps assembly coordinates. Each STL is a single upright sleeve.
        mesh = folder / f"rear-bushing-ID{bore:.2f}.stl"
        local = c.move(sleeve, x=-x, y=-y, z=6.5-z)
        profile = {(h, d) for h in (0., 13.) for d in (bore, 7.90)}
        triangles = write_round_stl(mesh, local, profile)
        results["files"][mesh.name] = digest(mesh)
        results["options"].append(dict(filename=mesh.name, bore=bore, od=7.90,
            length=13., wall=round((7.90-bore)/2,2), nominal_gaps=gaps, triangles=triangles))
    report(HERE / "bushing.json", results)
    print("PASS", results["options"])


if __name__ == "__main__":
    build()
