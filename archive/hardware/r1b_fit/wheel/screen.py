"""Check measured parts against the stock shaft, key and belt plane. No CAD required."""

import argparse
import json
import math
from pathlib import Path
if __package__:
    from .crown import Crown
else:
    from crown import Crown


HERE = Path(__file__).resolve().parent
FIELDS = json.loads((HERE / "measurements.json").read_text(encoding="utf-8"))


def screen(data):
    extra = set(data) - FIELDS.keys()
    if extra:
        raise ValueError(f"Unknown measurements: {sorted(extra)}")
    v = FIELDS | data
    for k, x in v.items():
        if x is None:
            continue
        if k == "shaft_through_12":
            if type(x) is not bool:
                raise ValueError("shaft_through_12 must be true, false or null")
        elif type(x) not in (int, float) or not math.isfinite(x) or x <= 0:
            raise ValueError(f"{k}: expected positive measurement")
    missing = [k for k, x in v.items() if x is None]
    problems = []
    gaps = {}

    def have(*keys):
        return all(v[k] is not None for k in keys)

    # These are nominal callouts only. Measured bore and key fit tolerances
    # must be established separately, before shaft/key machining.
    for k, target in (("coupler_bore", 12), ("driver_bore", 10), ("driven_bore", 12),
                      ("coupler_key_width", 4), ("coupler_key_depth", 1.8),
                      ("belt_teeth", 153), ("pitch", 3), ("belt_width", 9)):
        if have(k) and v[k] != target:
            problems.append(f"{k} 规格与方案 A 的 {target:g} 不符")
    if v["shaft_through_12"] is False:
        problems.append("Ø12 无法贯穿，原联轴器方案暂停，复核轮辋中心孔及可换法兰")
    if have("coupler_key_usable_length") and v["coupler_key_usable_length"] < 16:
        problems.append("16 mm 试配键超出有效槽长")
    if have("diameter", "loaded_radius") and 2 * v["loaded_radius"] > v["diameter"]:
        problems.append("加载静半径大于自由半径，复核单位和测量基准")
    if have("diameter") and v["diameter"] > 175:
        problems.append("外径超过原车 Ø175 包络，重做跨桥和轴系干涉检查")
    if have("width", "projection", "seat_plus_A") and v["seat_plus_A"] > v["width"] / 2 + v["projection"] + 1e-6:
        problems.append("正侧接触面超出联轴器包络，复核基准")

    def gap(k, value, allow_contact=False):
        gaps[k] = round(value, 5)
        if value < -1e-6 or (not allow_contact and value <= 1e-6):
            problems.append(f"{k} 余量 {value:.3f} mm，复核轴向截面")

    # Negative-Y edge cannot cross the support; positive-Y edge cannot
    # cross the motor flange. An actual pilot inside the support may require
    # a separate radial study. The screening bounds assume a full shoulder.
    if have("driver_minus"):
        gap("20T至支承端面", 6.5 - v["driver_minus"])
    if have("driver_plus"):
        gap("20T至输出法兰", 5.5 - v["driver_plus"], True)
    if have("driven_minus"):
        gap("60T至左内圈扣除1mm垫后", 5.5 - v["driven_minus"], True)
        gaps["左内圈垫片理论厚度"] = round(6.5 - v["driven_minus"], 5)
    if have("width", "driven_plus"):
        gap("60T至胎侧", 34.5 - v["driven_plus"] - v["width"] / 2)
        if have("projection"):
            gaps["若反装凸台至60T"] = round(gaps["60T至胎侧"] - v["projection"], 5)
    if have("seat_minus", "driven_plus"):
        gap("带轮侧隔套理论长度", 34.5 - v["driven_plus"] - v["seat_minus"])
    if have("seat_plus_A"):
        gap("右侧隔套理论长度", 41 - v["seat_plus_A"])
    if have("width", "projection"):
        gap("凸台最外缘至右轴承", 41 - v["width"] / 2 - v["projection"])
    for prefix, title in (("driver", "20T"), ("driven", "60T")):
        if have(prefix + "_track", "belt_width"):
            gap(title + "单侧挡边余量", (v[prefix + "_track"] - v["belt_width"]) / 2)
        if have(prefix + "_track", prefix + "_minus", prefix + "_plus"):
            if v[prefix + "_track"] / 2 > min(v[prefix + "_minus"], v[prefix + "_plus"]):
                problems.append(title + " 齿面净宽大于测得包络，复核测量方向")
    crown = {}
    for k in ("diameter_at_minus_15","diameter_at_plus_15"):
        if not have("diameter",k):
            continue
        drop = (v["diameter"]-v[k])/2
        if not 0 < drop < 15 or (have("width") and v["width"] <= 30):
            problems.append(f"{k} 未落在有效圆冠上，复核胎中、测点、沟槽和自由外径")
            continue
        crown[k] = (15**2+drop**2)/(2*drop)
    if len(crown)==2:
        drop = (2*v["diameter"]-v["diameter_at_minus_15"]-v["diameter_at_plus_15"])/4
        radius = (15**2+drop**2)/(2*drop)
        if have("width"):
            try:
                proposed = Crown(diameter=v["diameter"],width=v["width"],crown_radius=radius)
                if proposed.join_y<15:
                    raise ValueError("Point past shoulder")
            except ValueError:
                problems.append("按现有 R7 胎肩无法在 ±15 处拟合主冠，需复测完整截面")
            else:
                crown["candidate_radius_mm"] = radius
    result = {"status": "复核冲突" if problems else ("待补实测" if missing else "轴向初筛无红项，仍需复核三维和试装"),
              "missing": missing, "review": problems, "axial_mm": gaps}
    if crown:
        result["inferred_crown_radii_mm"] = {k:round(x,5) for k,x in crown.items()}
    if have("loaded_radius"):
        result["above_ground_mm"] = {"dock": 205 + v["loaded_radius"], "deck": 310 + v["loaded_radius"]}
    if have("rollout_per_rev"):
        result["distance_per_motor_rev_mm_if_3_to_1"] = v["rollout_per_rev"] / 3
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, nargs="?", default=HERE / "measurements.json")
    args = parser.parse_args()
    result = screen(json.loads(args.input.read_text(encoding="utf-8-sig")))
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(1 if result["review"] else 2 if result["missing"] else 0)
