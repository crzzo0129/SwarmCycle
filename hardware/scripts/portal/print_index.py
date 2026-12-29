"""Produce checked print tables next to the active SW files, with no CAD session."""
from __future__ import annotations
from pathlib import Path
import hashlib, csv, os
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
SW=ROOT/'hardware/solidworks'
VEHICLE = SW / "整车"
PRINT = VEHICLE / "打印"
PLATE = PRINT / "RB-R02_右叉.3mf"
GROUPS = {
    "01_传动与支承": "E01 E02 E10 E11 L01 R01",
    "02_车架与安装件": "AXP M2B MF-019 MF-020A MF-020L MF-020R",
    "03_磁座与铰链": "MF-054A MF-054B MF-055A MF-055B MF-056B MF-057A MF-057B MF-058A",
    "04_仅几何试配": "D37 MF-034 MF-047 MF-059B",
}
FOLDERS = {code: folder for folder, codes in GROUPS.items() for code in codes.split()}
QUAL = VEHICLE / "校核"


def metrics(f):
    b=f.read_bytes()
    n=int.from_bytes(b[80:84],'little')
    if not n or len(b)!=84+50*n: raise ValueError(f'Expected binary STL: {f}')
    a=np.frombuffer(b,offset=84,dtype=[('normal','<f4',3),('p','<f4',(3,3)),('att','<u2')])['p'].astype(np.float64)
    flat=a.reshape(-1,3)
    size=np.ptp(flat,axis=0)
    # Imported STL vertices on the same edge may differ below one nanometre.
    _,index=np.unique(flat.round(6),axis=0,return_inverse=True)
    v=index.reshape(-1,3)
    edges=np.stack([v,np.roll(v,1,axis=1)],axis=-1).reshape(-1,2)
    if not np.isfinite(a).all() or np.any(edges[:,0]==edges[:,1]): raise ValueError(f)
    edges.sort(axis=1)
    _,counts=np.unique(edges,axis=0,return_counts=True)
    if np.any(counts!=2):raise ValueError(f'Open or non-manifold: {f}')
    a-=flat.mean(axis=0)
    vol=np.einsum('ij,ij->',np.cross(a[:,0],a[:,1]),a[:,2])/6.
    if vol<=0:raise ValueError(f'Unexpected winding: {f}')
    return n,[round(float(i),5) for i in size],round(float(vol),6),hashlib.sha256(b).hexdigest()


def rows(f):
    with f.open(encoding='utf-8-sig',newline='') as fp:
        return list(csv.reader(fp))[1:]


def write(f,data):
    with f.open('w',encoding='utf-8-sig',newline='') as fp:csv.writer(fp).writerows(data)


def print_files():
    """Resolve one current mesh per code. A second revision must never enter a release."""
    expected = {**FOLDERS, "M2A": "", **{"RB-" + code: "" for code in
                "M6 M7 M7G L02 R02 RA CANL CANU BUCL BUCU IMUC TEST".split()}}
    parts = {}
    for f in PRINT.rglob("*"):
        if f.suffix.lower() not in {".stl", ".3mf", ".gcode"} or not f.is_file():
            continue
        if f == PLATE:
            continue
        code = f.stem.split("_")[0]
        if (f.suffix.lower() != ".stl" or code in parts or code not in expected
                or f.parent != PRINT / expected[code] or not f.resolve().is_relative_to(PRINT)):
            raise ValueError(f"Unexpected print file: {f}")
        parts[code] = f
    if missing := expected.keys() - parts.keys():
        raise ValueError(f"Missing print files: {sorted(missing)}")
    return parts


def check_plate(parts):
    """Check the six embedded Bambu source names and facet counts before publishing."""
    from xml.etree import ElementTree
    from zipfile import ZipFile

    with ZipFile(PLATE) as z:
        if z.testzip() is not None:
            raise ValueError(PLATE)
        config = ElementTree.fromstring(z.read("Metadata/model_settings.config"))
    meshes = config.findall("object/part")
    names = [p.find("metadata[@key='source_file']").attrib["value"] for p in meshes]
    if sorted(names) != sorted(parts["RB-" + c].name for c in "L02 R02 BUCL BUCU CANL CANU".split()):
        raise ValueError(f"Wrong components in {PLATE}")
    for name, mesh in zip(names, meshes):
        with (PRINT / name).open("rb") as f:
            f.seek(80)
            if int.from_bytes(f.read(4), "little") != int(mesh.find("mesh_stat").attrib["face_count"]):
                raise ValueError(f"Check plate against current STL: {name}")


def generate():
    parts = print_files()
    check_plate(parts)
    bom = {r[0]: r for r in rows(VEHICLE / "整车零件清单.csv")}
    QUAL.mkdir(exist_ok=True)
    manifest = [["件号", "相对位置", "三角面数", "SHA256"]]
    checks = [["编号", "路径", "长_mm", "宽_mm", "高_mm", "三角面数", "闭合网格体积_mm3",
               "原实体体积_mm3", "SHA256", "每边连接两个面"]]
    local = [["件号", "打印件（相对 solidworks）", "用途", "建议试打数量", "外形_mm",
              "对应模型（相对 solidworks）", "三角面数", "SHA256"]]
    previous = QUAL / "打印网格复核.csv"
    old = {r[8]: r[7] for r in rows(previous)} if previous.exists() else {}
    for code in sorted(parts, key=lambda c: (not c.startswith("RB-"), c)):
        f = parts[code]
        qty, model, use = 1, "", "试孔样片"
        if code != "RB-TEST":
            _, _, count, _, model = bom[code]
            qty = int(count)
            if qty < 1 or not (SW / model).is_file():
                raise ValueError(code)
            use = ("电子舱装车件" if code.startswith("RB-") else
                   "原朝向，M4 孔深 8 mm" if code == "M2A" else
                   "几何试配" if f.parent.name == "04_仅几何试配" else "装车件")
        n, size, vol, digest = metrics(f)
        dim = " × ".join(f"{x:g}" for x in size)
        local.append([code, f.relative_to(SW).as_posix(), use, qty, dim, model, n, digest])
        rel = Path(os.path.relpath(f, QUAL)).as_posix()
        manifest.append([code, rel, n, digest])
        checks.append([code, rel, *size, n, vol, old.get(digest, ""), digest, "是"])
    write(VEHICLE / "整车打印清单.csv", local)
    write(QUAL / "打印包清单.csv", manifest)
    write(previous, checks)
    print("Checked closed STL meshes", len(parts), "quantity", sum(r[3] for r in local[1:]))


if __name__ == "__main__":
    generate()
