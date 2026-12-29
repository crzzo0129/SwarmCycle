"""Refresh current trial STLs from the accepted STEP components and check closed mesh edges."""
from pathlib import Path
import math, json, hashlib, tempfile
if not (Path(__file__).resolve().parents[3] / "archive/hardware/r1b_fit").is_dir():
    raise SystemExit("刷新试配件需要从 GitHub 的 hardware-history 分支临时取回 archive/，详见 hardware/README.md。")

from archive.hardware.r1b_fit import core as c
from archive.hardware.r1b_fit.battery.verify import printable
from .print_index import PRINT as DEST, ROOT

SRC=ROOT/'archive/hardware/electronics/r1b_layout/secured/parts'
FILES={
    'M2B':('M2B-secured','02_车架与安装件/M2B_护笼_AUX圆角让位.stl','Y',-90),
    'AXP':('Aux-shelf','02_车架与安装件/AXP_线束绑扎板.stl','X',0),
    'MF-047':('MF-047','04_仅几何试配/MF-047_圆角顶板_几何试配.stl','X',0),
}

def export(dest=DEST):
    index=json.loads((SRC.parent/'parts.json').read_bytes())
    (ROOT/'tmp').mkdir(exist_ok=True)
    b=c.b
    for code,(stem,target,axis,angle) in FILES.items():
        source=SRC/(stem+'.step')
        if hashlib.sha256(source.read_bytes()).hexdigest()!=index[stem]['sha256']:
            raise ValueError('Source changed: '+stem)
        g=b.read_step(source)
        if angle:
            rot=b.gp_Trsf()
            rot.SetRotation(b.gp_Ax1(b.gp_Pnt(),b.gp_Dir(*getattr(b,axis))),math.radians(angle))
            g=b.BRepBuilderAPI_Transform(g,rot,True).Shape()
        path=dest/target
        path.parent.mkdir(parents=True,exist_ok=True)
        # OCC's binary STL writer only accepts an ANSI-safe filename on this build.
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as temp:
            stl=Path(temp)/(code+'.stl')
            result=printable(stl,g)
            stl.replace(path)
        print(code,round(c.vol(g),5),result,flush=True)

if __name__ == "__main__":
    from hardware.electronics.assembly import build, prints
    from .print_index import generate

    export()
    prints.write(dict(c.leaves(build.STEP)))
    generate()
