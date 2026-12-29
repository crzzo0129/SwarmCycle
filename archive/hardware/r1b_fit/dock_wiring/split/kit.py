"""Check the related outputs together, then bundle only the reviewed trial files."""
from __future__ import annotations

import csv
from hashlib import sha256
import json
from pathlib import Path
import re
from zipfile import ZipFile, ZIP_DEFLATED

HERE=Path(__file__).resolve().parent
OUT=HERE.parents[3]/"outputs"/"SwarmCycle-R1B-split-trial.zip"


def require(value,message):
    if not value:
        raise ValueError(message)


def audit():
    def record(file):
        return json.loads((HERE/file).read_text(encoding="utf-8"))
    checks=record("checks.json")
    access=record("access.json")
    reserve=record("reserve.json")
    require(checks["exports"]==access["exports"],"Rerun the exported assembly test")
    require(reserve["baseline_sha256"]==checks["exports"][0]["sha256"],"Rerun reserve.py")
    hashes={row["file"]:row["sha256"] for row in checks["exports"]}
    hashes["reserve.step"]=reserve["alternative_sha256"]
    for row in access["single_parts"]:
        hashes["parts/"+row["file"]]=row["sha256"]
    require(len(hashes)==12,"Missing component")
    pin=record("pin.json")
    require(pin["source_sha256"]==hashes["rear_split.step"],"Rerun pin.py")
    require(set(pin["files"])=={"rear-pin-D6.step","rear-pin-D6.stl"},"Missing MF-059")
    hashes.update({"parts/"+k:v for k,v in pin["files"].items()})
    sleeve=record("bushing.json")
    require(sleeve["source_sha256"]==hashes["rear_split.step"],"Rerun bushing.py")
    require(set(sleeve["files"])=={"rear-bushing.step","rear-bushing-ID6.10.stl",
            "rear-bushing-ID6.30.stl"},"Missing MF-058")
    hashes.update({"parts/"+k:v for k,v in sleeve["files"].items()})
    for file,value in hashes.items():
        require(sha256((HERE/file).read_bytes()).hexdigest()==value,"Stale "+file)
    for section in (checks,access):
        require(section["swing"]["poses"]==61,"Sweep")
        require(section["fit"]["min_pair_gap_mm"]>.3,"Cable pair")
    require(len(reserve["tests"])==5 and len(reserve["additional_mm"])==8,"Storage")
    require(all(abs(g-checks["service_target"])<.01 for g in reserve["additional_mm"].values()),
            "Lead storage")
    require(all(t["tension"]["poses"]==17 for t in reserve["tests"][::4]),"Slide positions")
    page=(HERE/"index.html").read_text(encoding="utf-8")
    require('/*DATA*/' not in page and '/*LIB*/' not in page,"Rebuild the page")
    data,_=json.JSONDecoder().raw_decode(page.rsplit("const D=",1)[1])
    require(data["rows"]==checks["rows"] and len(data["parts"])==117,"Wrong viewer dataset")
    for side in ("front","rear","left","right"):
        pocket=checks["assembly"][side]["pocket"]
        require(pocket==access["bench"][side]["pocket"]==data["sides"][side]["pocket"],
                "Pocket dimensions differ between model, export and viewer for "+side)
    rows=list(csv.reader((HERE/"wires.csv").read_text(encoding="utf-8-sig").splitlines()))[1:]
    require(len(rows)==len(checks["rows"])==8,"Wire count")
    for csv_row,model in zip(rows,checks["rows"]):
        require(csv_row[1]==model["pin"],"Pin number")
        for col,field in ((9,"to_clamp"),(11,"allowance"),(14,"with_service"),(15,"margin")):
            require(abs(float(csv_row[col])-model[field])<.001,model["pin"]+" "+field)
        require(abs(model["to_face"]+model["depth"]+model["strip"]-model["to_clamp"])<.001,
                "Terminal budget")
    return [*hashes,"checks.json","access.json","reserve.json","pin.json","bushing.json",
            "index.html","wires.csv"]


def build():
    items=audit()
    guide=(HERE/"README.md").read_text(encoding="utf-8").split("## 再生成")[0]
    # Omit links back to the developer checkout from the portable copy.
    guide=re.sub(r"(?m)^.*\]\(sw/README\.md\).*$",
                 "可编辑的 SolidWorks 零件和装配见另一个压缩包 `SwarmCycle_R1B_editable_SW2025.zip`。",guide)
    guide=re.sub(r"\[([^\]]+)\]\(\.\./[^)]+\)",r"\1",guide)
    for link in re.findall(r"\]\(([^)]+)\)",guide):
        require(link.startswith("https://") or link in items or link=="parts/","Broken link "+link)
    OUT.parent.mkdir(exist_ok=True)
    with ZipFile(OUT,"w",compression=ZIP_DEFLATED,compresslevel=9) as z:
        z.writestr("README.md",guide.encode("utf-8"))
        for relative in items:
            z.write(HERE/relative,relative)
    with ZipFile(OUT) as z:
        require(z.testzip() is None and len(z.namelist())==len(items)+1,"ZIP test")
        for relative in items:
            require(z.read(relative)==(HERE/relative).read_bytes(),"Archive mismatch "+relative)
    print("PASS",OUT,len(items)+1,"files",OUT.stat().st_size,"bytes")


if __name__=="__main__":
    build()
