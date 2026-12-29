"""Optional MuJoCo surface test. No dynamics, actuation or changes to the Ø175 reference."""
import argparse
import json
import math
import hashlib
from pathlib import Path
import mujoco as mj
if __package__:
    from .design import Fit
else:
    from design import Fit

HERE = Path(__file__).resolve().parent
FOLDER = HERE/"reference/contact"

# The fixture only uses the kinematic collision query. The unit mass is a
# placeholder required by the free joint. Nothing here measures tyre inertia.
XML = """<mujoco model="tire support check">
  <option gravity="0 0 0"/>
  <asset>
    <mesh name="skin" file="tire_visual_m.stl" inertia="shell"/>
    <mesh name="outer" file="tire_contact_m.stl"/>
  </asset>
  <worldbody>
    <geom type="plane" size="0 0 .01"/>
    <body name="fixture">
      <freejoint/>
      <geom name="tyre" type="mesh" mesh="skin" mass="0" contype="0" conaffinity="0"/>
      <geom name="contact" type="mesh" mesh="outer" mass="1" rgba="0 0 0 0"/>
    </body>
  </worldbody>
</mujoco>"""


def run():
    spec = json.loads((FOLDER.parent/"audit.json").read_text(encoding="utf8"))
    p = Fit(**spec["nominal_or_input_dimensions"]).profile()
    files = json.loads((FOLDER/"meshes.json").read_text(encoding="utf8"))
    assets = {k:(FOLDER/k).read_bytes() for k in ("tire_visual_m.stl","tire_contact_m.stl")}
    for name,data in assets.items():
        if files["sha256"]["contact/"+name] != hashlib.sha256(data).hexdigest():
            raise ValueError("Stale mesh "+name)
    model = mj.MjModel.from_xml_string(XML,assets=assets)
    data = mj.MjData(model)
    probes = []
    # Analytic tangent placed 0.25 mm below the test plane. The deepest
    # penetration should equal that offset less the inscribed mesh error.
    for angle in [i/2 for i in range(-60,61)]:
        h = p.contact(angle)["axle_height_mm"]
        for phase in (0, .25, .5):
            x = math.radians(angle)/2
            y = math.pi/files["sectors"]*phase
            cx,sx,cy,sy = math.cos(x),math.sin(x),math.cos(y),math.sin(y)
            data.qpos[:] = [0,0,(h-.25)/1000, cx*cy,sx*cy,cx*sy,sx*sy]
            mj.mj_forward(model,data)
            if not data.ncon or any(set(map(int,c.geom))!={0,2} for c in data.contact):
                raise ValueError("Invalid contact geometry")
            error = .25+1000*min(ct.dist for ct in data.contact)
            if not -1e-5 <= error <= .025:
                raise ValueError((angle,phase,error))
            probes.append(dict(roll_deg=angle,spin_sector_fraction=phase,error_mm=error))
    return dict(mujoco=mj.__version__,poses=len(probes),roll_deg=[-30,30],roll_increment_deg=.5,
                spin_sector_fractions=[0,.25,.5],worst=max(probes,key=lambda x:abs(x["error_mm"])),
                mesh_sha256=files["sha256"],scope="Rigid support only. No physical test, deformation, friction or load model.")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write",action="store_true")
    args=parser.parse_args()
    payload=json.dumps(run(),indent=2,allow_nan=False)+"\n"
    if args.write:
        (FOLDER/"mujoco_check.json").write_text(payload,encoding="utf8")
    print(payload,end="")
