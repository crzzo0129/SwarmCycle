"""Build the self-contained wheel view and wheel-local support meshes."""
import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from core import b, HW
from wheel.design import Fit, make
from wheel.crown import tire_and_rim
from wheel.mesh import tessellate, wheel_mesh, export_meshes

REF = HERE/"reference"


def read(file):
    return file.read_text(encoding="utf-8")


def main():
    study = json.loads(read(REF/"audit.json"))
    fit = Fit(**study["nominal_or_input_dimensions"])
    profile = fit.profile()
    if any(study["tire"][key] != value for key,value in json.loads(json.dumps(profile.summary())).items()):
        raise ValueError("Run wheel/check.py first")
    wheel = make(b, "A", fit)
    tire,_ = tire_and_rim(b,wheel[0][1])
    if abs(b.volume(tire)-study["tire"]["volume_mm3"]) > .001:
        raise ValueError("Stale wheel STEP")
    body = wheel_mesh(b,wheel[0][1])
    data = dict(profile=profile.summary(),z=b.WHEEL_Z,wheel=body,coupler=tessellate(b,wheel[1][1]))
    lib = HW/"scripts/viewer_lib"
    three = "/*\n"+read(lib/"three-LICENSE.txt")+"\n*/\n"+read(lib/"three.min.js")
    html = (read(HERE/"crown.in.html").replace("/* THREE */",three)
            .replace("/* MATERIAL */",read(HERE/"surface.js"))
            .replace("/* MODEL */",json.dumps(data,separators=(",",":"),allow_nan=False)))
    (HERE/"crown.html").write_text(html,encoding="utf8")
    report = export_meshes(b,profile,body,REF)
    names = ["tire_crowned.step","contact/tire_contact_m.stl","contact/tire_visual_m.stl"]
    report["sha256"] = {name:hashlib.sha256((REF/name).read_bytes()).hexdigest() for name in names}
    (REF/"contact/meshes.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n",encoding="utf8")
    print("Wrote wheel view, visual mesh and contact mesh. Max support error (mm)",report["max_discrete_support_error_mm"])


if __name__=="__main__":
    main()
