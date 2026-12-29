"""Extract MF-059 from the rear assembly. Printed copies are for unloaded fit checks."""
from __future__ import annotations

from collections import Counter
import math
import struct

import numpy as np

from ..geometry import axis_hits, b, c, digest, report, shape_ok
from ..export import write
from .arm import HERE


PIN_PROFILE = {(0.,9.4),(1.4,9.4),(1.4,6.),(25.9,6.),(25.9,4.8),
               (27.,4.8),(27.,6.),(27.6,6.)}


def check_mesh(path, volume, profile=PIN_PROFILE):
    data = path.read_bytes()
    size, = struct.unpack_from("<I", data, 80)
    if not size or len(data) != 84 + 50*size:
        raise ValueError("Invalid binary STL")
    edges = Counter()
    triangles = []
    for row in struct.iter_unpack("<12fH", data[84:]):
        tri = [tuple(row[i:i+3]) for i in (3, 6, 9)]
        if len(set(tri)) != 3:
            raise ValueError("Collapsed facet")
        edges.update(zip(tri, tri[1:] + tri[:1]))
        triangles.append(tri)
    if any(n != 1 or edges[v, u] != 1 for (u, v), n in edges.items()):
        raise ValueError("Open or inconsistently oriented mesh")
    a, b0, d = np.asarray(triangles).transpose(1, 0, 2)
    mesh_volume = np.einsum("ij,ij->", a, np.cross(b0, d))/6
    if abs(mesh_volume-volume) > .0002 * volume:
        raise ValueError("Mesh volume mismatch")
    # Diameter at each circular edge in the print coordinate system.
    rings = {(round(z, 4), round(2*math.hypot(x,y), 4)) for x,y,z in
             (pt for edge in edges for pt in edge)}
    if rings != profile:
        raise ValueError(f"Unexpected profile of {path.name}: {sorted(rings)[:12]}")
    return size


def write_round_stl(stl, local, profile):
    """Mesh a pin or sleeve on the bed, then verify the actual binary output."""
    b.BRepMesh_IncrementalMesh(local, .001, False, 4*math.pi/255.95, True)
    writer = b.StlAPI_Writer()
    writer.ASCIIMode = False
    if not writer.Write(local,str(stl)):
        raise OSError(stl)
    data = bytearray(stl.read_bytes())
    for start in range(84,len(data),50):
        for offset in range(start+12,start+48,4):
            if abs(struct.unpack_from("<f",data,offset)[0]) < 1e-8:
                struct.pack_into("<f",data,offset,0.)
    stl.write_bytes(data)
    return check_mesh(stl, c.vol(local), profile)


def build():
    source = HERE / "rear_split.step"
    parts = {label.split()[0]:g for label,g in c.leaves(source)}
    pin = parts["162"]
    shape_ok(pin)
    if axis_hits(pin, origin=(128,0,0), hi=10) != [3.] or c.distance(pin,parts["157"]) != .05:
        raise ValueError("Recheck pin and sleeve diameters")
    if any(c.common(pin, g) > .00001 for key,g in parts.items() if key != "162"):
        raise ValueError("Pin interferes with rear assembly")
    folder = HERE / "parts"
    folder.mkdir(exist_ok=True)
    step = folder / "rear-pin-D6.step"
    stl = step.with_suffix(".stl")
    write(step, {"MF-059":[("MF-059 · Ø6 后座销轴",pin,"steel")]})
    # Keep STEP at vehicle coordinates. Place the head flat on the print bed.
    local = c.move(pin, x=128., z=308.4, rot_x=180)
    facets = write_round_stl(stl, local, PIN_PROFILE)
    report(HERE/"pin.json", dict(source_sha256=digest(source),units="mm",
           use="unloaded fit only",diameter=6.,length_under_head=26.2,
           overall_length=27.6,radial_gap_to_bushing=.05,triangles=facets,
           files={p.name:digest(p) for p in (stl,step)}))
    print("PASS MF-059", facets, "facets", stl)


if __name__ == "__main__":
    build()
