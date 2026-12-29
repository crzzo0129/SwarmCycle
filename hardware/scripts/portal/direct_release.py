"""Validate assembly references and build the offline SwarmCycle delivery."""
from collections import Counter
import json
from pathlib import Path
import posixpath
import re
from tempfile import TemporaryDirectory
from urllib.parse import unquote, urlsplit
from zipfile import ZIP_DEFLATED, ZipFile

from . import build
from .build import BAY, ELECTRONICS, REPORT, ROOT, SW, TOP, VEHICLE, ZIP, relative, sha
from .print_index import rows


def check_links(files):
    """An extracted manual or viewer must not rely on files outside the delivery."""
    available = {"index.html", *files}
    for name, path in files.items():
        if path.suffix.lower() == ".md":
            links = re.findall(r"\]\(([^)]+)\)", path.read_text(encoding="utf-8-sig"))
        elif path.suffix.lower() == ".html":
            links = re.findall(r"""<(?:script|img|link|a)\b[^>]*?\s(?:src|href)=["']([^"']+)""",
                               path.read_text(encoding="utf-8-sig"), re.I)
        else:
            continue
        for link in links:
            if link.startswith(("#", "data:", "blob:")):
                continue
            url = urlsplit(link)
            if url.scheme or url.netloc:
                continue
            dest = posixpath.normpath(posixpath.join(posixpath.dirname(name), unquote(url.path)))
            if dest not in available and not any(p.startswith(dest + "/") for p in available):
                raise ValueError(f"{name}: missing package target {link}")


def check_exploded(poses, count):
    """Each exported step must produce the documented cumulative translation."""
    motions = json.loads((VEHICLE / "爆炸分组.json").read_bytes())
    steps = rows(VEHICLE / "爆炸步骤.csv")
    if len(motions) != count or len(steps) != count:
        raise ValueError("爆炸视图步数与校核记录不一致")
    offsets = [[0, 0, 0] for _ in poses]
    for (axis, amount, ids), (number, _, qty, direction, mm) in zip(motions, steps):
        if (len(set(ids)) != len(ids) or len(ids) != int(qty) or axis not in (0, 1, 2)
                or direction != ("-" if amount < 0 else "+") + "XYZ"[axis]
                or abs(amount) != float(mm) or min(ids) < 0 or max(ids) >= len(poses)):
            raise ValueError(f"请复核爆炸步骤 {number}")
        for i in ids:
            offsets[i][axis] += amount
    if any(offset != list(map(float, row[-3:])) for offset, row in zip(offsets, poses)):
        raise ValueError("爆炸分组与整车装配索引的位移不一致")


def checked_files(catalog=None):
    if catalog is None:
        catalog = build.data(portable=True)
    files = build.package_files(catalog["items"])
    result = json.loads(REPORT.read_bytes())
    refs = result["linked_sha256"]
    if (SW / result["assembly"] != TOP or sha(TOP) != result["sha256"]
            or result["interferences"] or result["instances"] != result["verified_exploded_positions"]
            or result["linked_files"] != len(refs)):
        raise ValueError("请复核整车总装、引用与爆炸位置")
    if not result["electronic_step_sha256"] == sha(ELECTRONICS) == json.loads(
            (BAY / "check.json").read_bytes())["sha256"]:
        raise ValueError("电子舱 STEP 与装配校核不一致")
    for name in ("SwarmCycle.step", "SwarmCycle.js"):
        if sha(build.CAD / name) != result["exports"][name]:
            raise ValueError(f"请复核整车导出文件 {name}")
    for name, expected in refs.items():
        path = (SW / name).resolve(strict=True)
        if (not path.is_relative_to(SW) or path.name.startswith(("~", ".$"))
                or relative(path) not in files or sha(path) != expected):
            raise ValueError(f"Unverified SolidWorks reference {name}")
    poses = rows(VEHICLE / "整车装配索引.csv")
    parts = {n for n in refs if n.lower().endswith(".sldprt")}
    bom = {r[0]: r for r in rows(VEHICLE / "整车零件清单.csv")}
    if (len(poses) != result["instances"] or len(parts) != result["unique_files"]
            or Counter(r[2] for r in poses) != {r[4]: int(r[2]) for r in bom.values()}):
        raise ValueError("装配索引与整车零件数量不一致")
    check_exploded(poses, result["explode_steps"])
    for code, name, _, qty, _, model, _, expected in rows(VEHICLE / "整车打印清单.csv"):
        if ((not model) != (code == "RB-TEST") or expected != sha(SW / name)
                or model and (model not in parts or bom[code][4] != model or bom[code][2] != qty)):
            raise ValueError(f"Unverified print mesh {name}")
    models = [p.stem.split("_")[0] for p in (VEHICLE / "建模").glob("RB-*.step")]
    if not (Counter(models) == Counter(r[1] for r in rows(VEHICLE / "装配清单.csv"))
            == Counter(result["converted"].keys())):
        raise ValueError("STEP 文件与导入记录不一致")
    for item in catalog["items"]:
        if "pair" in item and item["pair"] not in files:
            raise ValueError(f"Missing paired file {item['pair']}")
    check_links(files)
    return files


def package():
    catalog = build.data(portable=True)
    files = checked_files(catalog)
    page = build.render(catalog).encode("utf-8")
    ZIP.parent.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=ZIP.parent) as directory:
        staging = Path(directory) / ZIP.name
        with ZipFile(staging, "w", ZIP_DEFLATED, compresslevel=4) as z:
            z.writestr("index.html", page)
            for name, path in files.items():
                z.write(path, name)
        with ZipFile(staging) as z:
            if z.namelist() != ["index.html", *files] or z.read("index.html") != page:
                raise ValueError("Archive contents differ from the catalogue")
            for name, path in files.items():
                if z.read(name) != path.read_bytes():
                    raise ValueError(f"Archive entry differs from local file {name}")
        staging.replace(ZIP)
    print("Verified", len(files) + 1, "entries", Counter(p.suffix for p in files.values()), sha(ZIP))


if __name__ == "__main__":
    package()
