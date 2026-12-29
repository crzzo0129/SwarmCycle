"""Check saved R1B results and evidence without running OpenCascade or touching devices."""
import csv, hashlib, json, math, re, struct, subprocess, sys
from collections import Counter
from pathlib import Path
from purchases import build

HERE = Path(__file__).resolve().parent
HW = HERE.parent


def check(condition, label):
    if not condition:
        raise ValueError(label)


def read(name):
    return json.loads((HERE / name).read_text(encoding="utf-8"))


def integrity():
    c = read("clearance.json")
    for path in (HW/"cad/SwarmCycle_R1B_magnetic_flat.step", HW.parents[1] / 'hardware'/"electronics/mag4/Mag4.step", HW/"cad/mass_properties.json"):
        check(hashlib.sha256(path.read_bytes()).hexdigest() == c["source_sha256"][path.name], path)
    for doc in HERE.rglob("*.md"):
        for ref in re.findall(r"\]\(([^)]+)\)", doc.read_text(encoding="utf-8")):
            if not ref.startswith(("https://", "http://", "#")):
                check((doc.parent / ref.split("#")[0]).exists(), (doc, ref))
    for file in HERE.rglob("*.step"):
        check(file.read_bytes().strip().endswith(b"END-ISO-10303-21;"), file)
    stock = read("stock.json")
    check(stock == json.loads(json.dumps(build())), "Refresh order mapping")
    check(len(stock["orders"]) == 16 and len(stock["items"]) == 120, "BOM count")
    status = Counter(row[4] for row in stock["orders"])
    check(status == {"已发货":5, "卖家已发货":1, "交易成功":8, "交易关闭":2}, status)
    gaps = {r[0]: r[9] for r in stock["items"] if r[6]=="核样后补"}
    check(gaps == {"B03":1,"M01":2}, gaps)
    with (HERE/"single_unit.csv").open(encoding="utf-8-sig",newline="") as f:
        records = list(csv.reader(f))[1:]
    check(records == [["" if x is None else str(x) for x in r] for r in stock["items"]], "CSV")
    html = (HERE/"inventory.html").read_text(encoding="utf8")
    check(html == (HERE/"inventory.in.html").read_text(encoding="utf8").replace(
        "/*STOCK*/",json.dumps(stock,ensure_ascii=False)), "Inventory page")
    return c


def fit(c):
    e, b = read("export_checks.json"), read("battery/fit_check.json")
    check(c["parts"] == e["STEP"]["leaves"] == 259, "STEP count")
    check(not any(c[x] for x in ("invalid","static_hits_mm3","duct_hits","upper_access_hits")), "Assembly")
    check(not e["STEP"]["invalid_after_import"] and abs(e["STEP"]["volume_delta_mm3"]) < 0.001, "STEP readback")
    check(len(e["docking"]) == 19 and not any(e["docking"].values()), "Dock checks")
    samples = c["travel"]["samples"]
    check([r["dz_mm"] for r in samples] == [x/2 for x in range(-8,9)], "Travel samples")
    check(all(not r["collisions"] and min(r[k] for k in ("M5_Pi","M5_MAG4","motor_floor","M5_frame")) >= 1.0 for r in samples), "Travel gaps")
    check(samples[8]["pitch_length_mm"] == 459, "Belt length")
    with (HERE/"travel.csv").open(encoding="utf-8-sig",newline="") as f:
        check([{k:json.loads(v) for k,v in row.items()} for row in csv.DictReader(f)] == samples, "Travel CSV")
    check(all(v > 1e-5 for k,v in c["travel"].items() if k.startswith("original_")), "Old slide controls")
    check(c["original_floor_plug_mm3"] > 0 and c["blocked_usb_lower_mm3"] > 0 and c["rear_trial_hits_mm3"], "Placement controls")
    sweep = c["drawer_135mm_hits"]
    check(not sweep["0"] and not sweep["0.3"] and sweep["0.5"], "Drawer tolerances")
    check(b["source_sha256"] == c["source_sha256"][b["source"]], "Battery study version")
    check(not any(b["excess_outside_proxy_mm3"].values()) and b["sweep"]["travel_mm"] == 135, "Drawer sweep")
    check(not b["lead_probe"]["3.5x14_sweep"]["overlap_mm3"] and b["lead_probe"]["5x14_negative"]["overlap_mm3"], "Lead probe")
    wheel = read("wheel/reference/audit.json")
    from wheel.design import Fit
    profile = json.loads(json.dumps(Fit().profile().summary()))
    tire = wheel["tire"]
    check(c["tire_profile"] == profile and all(tire[k]==v for k,v in profile.items()), "Crown parameters")
    check(len(tire["poses"])==63 and tire["max_height_error_mm"]<.0001
          and tire["max_point_error_mm"]<.002, "STEP rolling support")
    mesh = read("wheel/reference/contact/meshes.json")
    for name,digest in mesh["sha256"].items():
        check(hashlib.sha256((HERE/"wheel/reference"/name).read_bytes()).hexdigest()==digest,name)
    check(mesh["max_discrete_support_error_mm"]<.025 and mesh["contact"]["closed_and_oriented"]
          and mesh["visual"]["closed_and_oriented"], "Wheel meshes")
    sim = read("wheel/reference/contact/mujoco_check.json")
    check(sim["poses"]==363 and abs(sim["worst"]["error_mm"]) < .025,"MuJoCo support")
    for name in ("contact/tire_visual_m.stl","contact/tire_contact_m.stl"):
        check(mesh["sha256"][name]==sim["mesh_sha256"][name],"Rerun wheel/check_contact.py --write")
    for k in ("A", "B"):
        a = wheel[k]
        check(a["tested_pairs_including_bbox_rejects"] == 1134 and not a["overlaps_above_0.0001_mm3"], k)
        check((HERE/"wheel/reference"/a["step_readback_bounds_and_volume"]).is_file(), k)
    stls = {"battery/"+k:v for k,v in b["stl"].items()}
    stls.update({k:e[k] for k in ("service_floor","M5_relief")})
    check(len(stls) == 6, "STL inventory")
    for stem, meta in stls.items():
        path = HERE/(stem+".stl")
        data = path.read_bytes()
        count, = struct.unpack_from("<I",data,80)
        check(count == meta["triangles"] and len(data)==84+50*count and path.with_suffix(".step").is_file(), path)
        edges = Counter()
        for row in struct.iter_unpack("<12fH",data[84:]):
            pts = [tuple(round(x,5) for x in row[i:i+3]) for i in (3,6,9)]
            check(len(set(pts)) == 3, path)
            edges.update(tuple(sorted((pts[i-1],pts[i]))) for i in range(3))
        check(set(edges.values()) == {2}, path)


def mass_and_power():
    m = read("mass.json")["after"]
    rows = m["rows"]
    mass = sum(r["mass_g"] for r in rows)
    check(math.isclose(mass,m["mass_g"]) and len(rows)==260, "Mass")
    for i in range(3):
        check(math.isclose(m["center_mm"][i],sum(r["mass_g"]*r["center_mm"][i] for r in rows)/mass), "CoM")
        tensor = m["I_com_kg_m2"]
        check(tensor[i][i] > 0 and all(math.isclose(tensor[i][j],tensor[j][i]) for j in range(3)), "Inertia")
    p = read("electrical/estimates.json")
    check(p == json.loads(subprocess.check_output([sys.executable,"-B",str(HERE/"electrical/check.py")])), "Power estimates")
    check(p["support"]["archive_matches"] == 18, "Archive")
    check(not p["power"]["dc_cases"][-1]["within_ordered_PD_label_9_to_24V"], "PD voltage check")


def reread_cad():
    from core import b, leaves
    from battery.verify import validity
    from wheel.crown import tire_and_rim
    tire = validity(b.read_step(HERE/"wheel/reference/tire_crowned.step"))
    check(tire["solids"]==1 and abs(tire["volume_mm3"]-read("wheel/reference/audit.json")["tire"]["volume_mm3"])<.001, "Standalone tire")
    e, bat = read("export_checks.json"), read("battery/fit_check.json")
    ref = {key:e[key] for key in ("M5_relief","service_floor")}
    ref.update({"battery/"+k:v for k,v in bat["trial_coupons"].items()})
    ref.update({"battery/M6_nut_seats":bat["parts"]["M6"],"battery/M7_drawer":bat["parts"]["M7"]})
    for stem, meta in ref.items():
        result = validity(b.read_step(HERE/(stem+".step")))
        check(result["solids"] == 1 and abs(result["volume_mm3"]-meta["volume_mm3"]) < .001, stem)
        check(all(abs(a-b) < .001 for a,b in zip(result["bbox_mm"],meta["bbox_mm"])), stem)
    for stem, count in [("R1B_fit",259),("battery/battery_fit",7),
                        ("wheel/reference/wheel_A",21),("wheel/reference/wheel_B",21)]:
        parts = list(leaves(HERE/(stem+".step")))
        check(len(parts)==count, (stem,len(parts)))
        if not stem.startswith("battery/"):
            wheel, = [s for n,s in parts if n.startswith("WHEELTEC") and "圆冠" in n]
            check(validity(tire_and_rim(b,wheel)[0])==tire, stem+" tire consistency")
        for name, part in parts:
            check(b.BRepCheck_Analyzer(part).IsValid() and b.volume(part)>0, (stem,name))
    print("PASS: STEP readback for 6 trial parts, the crowned tire and 4 assemblies.")


if __name__ == "__main__":
    fit(integrity())
    mass_and_power()
    if "--cad" in sys.argv:
        reread_cad()
    print("PASS: sources and links, inventory, STEP reports, 17 travel and 19 dock poses, drawer, 2 wheel options, 6 STL edge checks, mass and power.")
