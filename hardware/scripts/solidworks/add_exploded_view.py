"""Rebuild the SwarmCycle assembly exploded view in SolidWorks."""


from __future__ import annotations

import argparse
import math
from pathlib import Path
import pythoncom
import win32com.client

ROOT = Path(__file__).resolve().parents[3]
MASTER_ASM = ROOT / "hardware" / "solidworks" / "整车" / "SwarmCycle.SLDASM"
PREVIEW_DIR = ROOT / "outputs" / "SwarmCycle"


def _clear_all_explode_steps(cfg) -> None:
    while True:
        n = int(cfg.GetNumberOfExplodeSteps)
        if n <= 0:
            break
        st = cfg.GetExplodeStep(n - 1)
        if st is None:
            st = cfg.GetExplodeStep(0)
        if st is None:
            break
        if not cfg.DeleteExplodeStep(st.Name):
            break


def _collect_leaf_components(doc):
    """Return list of (top_name, comp, (px_mm, py_mm, pz_mm)) for all part instances inside A01..A09."""
    items = []
    for comp in doc.GetComponents(False) or []:
        if Path(comp.GetPathName).suffix.lower() == ".sldasm":
            continue
        matrix = comp.Transform2.ArrayData
        top = comp.Name2.split("/", 1)[0]
        items.append((top, comp, tuple(x * 1000. for x in matrix[9:12])))
    return items


def _add_step(doc, cfg, sel_data, comps, axis_idx: int, rev: bool, dist_mm: float, label: str) -> bool:
    if not comps:
        return False
    doc.ClearSelection2(True)
    selected = 0
    for comp in comps:
        if comp.Select4(True, sel_data, False):
            selected += 1
    if selected != len(comps):
        raise RuntimeError(f"Failed to select all components for step '{label}'")
    err = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
    step = cfg.AddExplodeStep2(
        dist_mm * 1e-3, axis_idx, rev,
        0.0, 0, False, False, False, err,
    )
    if step is None:
        raise RuntimeError(f"AddExplodeStep2 failed for '{label}' (err={err.value})")
    print(f"  [OK] {label}: {len(comps):2d} parts ({'-' if rev else '+'}{'XYZ'[axis_idx]} {dist_mm:.0f} mm)", flush=True)
    return True


def _set_z_up_camera(doc, azim_deg: float, elev_deg: float) -> None:
    """Orient SolidWorks ActiveView so +Z is UP on screen (matching studio_exploded_*.png)."""
    az = math.radians(azim_deg)
    el = math.radians(elev_deg)
    # Camera look direction (from camera toward origin)
    # View vector (pointing FROM origin TO camera) = +Z_cam
    cz = (math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el))
    # World up = (0, 0, 1); X_cam = normalize(up x cz)
    rx = -cz[1]
    ry = cz[0]
    rn = math.hypot(rx, ry)
    cx = (rx / rn, ry / rn, 0.0)
    # Y_cam = cz x cx
    cy = (
        cz[1] * cx[2] - cz[2] * cx[1],
        cz[2] * cx[0] - cz[0] * cx[2],
        cz[0] * cx[1] - cz[1] * cx[0],
    )
    # SolidWorks Orientation3 is 3x3 row-major matrix mapping model -> view (rows = cx, cy, cz)
    # Wait: IMathTransform.ArrayData for view orientation uses columns or rows; test with MathUtility
    view = doc.ActiveView
    mt = view.Orientation3
    mt.ArrayData = win32com.client.VARIANT(
        pythoncom.VT_ARRAY | pythoncom.VT_R8,
        [
            cx[0], cy[0], cz[0],
            cx[1], cy[1], cz[1],
            cx[2], cy[2], cz[2],
            0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0,
        ],
    )
    view.Orientation3 = mt
    doc.ViewZoomtofit2()


def rebuild_steps(doc) -> int:
    cfg = doc.GetActiveConfiguration
    for view in doc.GetExplodedViewNames2(cfg.Name) or []:
        doc.ShowExploded2(False, view)
    if not doc.ForceRebuild3(True):
        raise RuntimeError("Failed to collapse assembly")
    if not doc.GetExplodedViewNames2(cfg.Name):
        if not bool(doc.CreateExplodedView):
            raise RuntimeError("CreateExplodedView returned False")
    _clear_all_explode_steps(cfg)
    assert int(cfg.GetNumberOfExplodeSteps) == 0, "Failed to clear existing explode steps"

    sel_data = doc.SelectionManager.CreateSelectData
    sel_data.Mark = 1

    items = _collect_leaf_components(doc)

    # Cache Name2 once per occurrence. Repeated out-of-process calls on the full
    # tree dominate rebuild time and the names remain stable while adding steps.
    # A03D, A05D and A06D keep the original group numbers in this revision.
    named = [(top[:3] + top[4:] if top.startswith(("A03D_", "A05D_", "A06D_")) else top,
              comp, comp.Name2, pos) for top, comp, pos in items]
    by_id = {id(comp): name for _, comp, name, _ in named}

    def pick(pred):
        return [comp for top, comp, name, pos in named if pred(top, name, pos)]

    def codes(*values):
        return pick(lambda t, n, p: number(n) in values)

    def number(name):
        leaf = name.rsplit("/", 1)[-1]
        if leaf.startswith("M2B手工防撞笼-"):
            return "M2B"
        code = leaf.split("_", 1)[0]
        return {"RB-M6": "MF-022", "RB-M7": "MF-023"}.get(code, code.removeprefix("RB-"))

    # Both fixed fork models are defined at the vehicle origin. Use part IDs for side.
    direct = bool(codes("PIS", "PIN", "RA"))
    fixed_drive = bool(codes("R01"))
    cabin_floor = pick(lambda t, n, p: "A07" in t and number(n) in {"MF-047", "MF-050", "E12"})
    cabin_roof  = pick(lambda t, n, p: "A07" in t and number(n) in {"MF-048", "E14"})
    cabin_door  = pick(lambda t, n, p: "A07" in t and "MF-049" in n)

    m6_ring     = pick(lambda t, n, p: "A03" in t and number(n) == "MF-022")
    dock_left   = pick(lambda t, n, p: "A08" in t and p[1] < -35.0)
    dock_right  = pick(lambda t, n, p: "A08" in t and p[1] >  35.0)
    dock_front  = pick(lambda t, n, p: "A08" in t and abs(p[1]) <= 35.0)
    # The rear fork, flange screws, pin and retainer leave with the frame.
    fixed_rear = {"MF-056B", "MF-059B", "MF-060R", "M4-FL",
                  "MF-056", "MF-053", "MF-059", "MF-060"}
    dock_rear_f = pick(lambda t, n, p: t.startswith("A09_") and number(n) in fixed_rear)
    dock_rear_h = pick(lambda t, n, p: t.startswith("A09_") and number(n) not in fixed_rear)

    batt_drawer = pick(lambda t, n, p: ("A03" in t and "MF-023" in n) or ("A06" in t and "MF-040" in n))
    elec_mos    = pick(lambda t, n, p: "A06" in t and ("MF-045" in n or "MF-046" in n))
    elec_rear   = pick(lambda t, n, p: "A06" in t and ("MF-043" in n or "MF-044" in n))
    elec_mid    = pick(lambda t, n, p: "A06" in t and ("MF-041" in n or "MF-042" in n))

    fork_left   = pick(lambda t, n, p: "A03" in t and ("MF-016" in n or "MF-024" in n))
    fork_right  = pick(lambda t, n, p: "A03" in t and "MF-017" in n)
    m4_left     = pick(lambda t, n, p: "A03" in t and any(k in n for k in ("MF-020", "MF-025")) and p[1] < 0.0)
    m4_right    = pick(lambda t, n, p: "A03" in t and any(k in n for k in ("MF-020", "MF-025")) and p[1] > 0.0)

    fly_left    = pick(lambda t, n, p: ("A04" in t and p[1] < 0.0) or ("A05" in t and ("MF-038b" in n or ("MF-037" in n and p[1] < 0.0))))
    fly_right   = pick(lambda t, n, p: ("A04" in t and p[1] > 0.0) or ("A05" in t and ("MF-038c" in n or ("MF-037" in n and p[1] > 0.0))))

    m2_rear     = pick(lambda t, n, p: ("A03" in t and "MF-018_" in n) or ("A05" in t and ("MF-033" in n or "MF-034" in n)))
    m2_enc_cap  = pick(lambda t, n, p: ("A03" in t and "MF-018b" in n) or ("A05" in t and "MF-038_" in n))
    mad = bool(codes("M2B"))
    if mad:
        # Limit M3-10 to the four outer fasteners, shared with the split magnetic seats.
        guard = pick(lambda t, n, p: t.startswith("A03_") and number(n) == "M2B")
        bolts = pick(lambda t, n, p: t.startswith("A03_") and number(n) == "M3-10")
        motor = pick(lambda t, n, p: t.startswith("A05_") and number(n) == "M2C")
        board = pick(lambda t, n, p: t.startswith("A05_") and number(n) in {"M2D", "M2E"})
        bridge = pick(lambda t, n, p: t.startswith("A03_") and number(n) in {"M2A", "M2F"})
        if tuple(map(len, (bridge, guard, bolts, motor, board))) != (5, 1, 4, 1, 2):
            raise RuntimeError("Incomplete MAD mount or drive")
        m2_rear += bridge + motor
        m2_enc_cap = board + guard + bolts

    m3_front    = pick(lambda t, n, p: ("A03" in t and "MF-019" in n) or ("A05" in t and any(k in n for k in ("MF-035", "MF-036", "MF-014"))))

    wheel_all   = pick(lambda t, n, p: "A01" in t)
    dd_pulley60 = pick(lambda t, n, p: "A02" in t and "MF-012" in n)
    dd_belt     = pick(lambda t, n, p: "A02" in t and "MF-015" in n)
    dd_motor    = pick(lambda t, n, p: ("A02" in t and any(k in n for k in ("MF-010", "MF-011", "MF-013", "MF-014"))) or ("A03" in t and "MF-021" in n))

    if fixed_drive:
        fork_left += pick(lambda t, n, p: (t.startswith("A03_") and
            (number(n) in {"L01", "L02", "LB1"} or (number(n) in {"LB2", "E14"} and p[1] < 0)))
            or (t.startswith("A02_") and number(n) in {"D39", "E14"}))
        fork_right += pick(lambda t, n, p: t.startswith("A03_") and
            (number(n) in {"R01", "R02", "RB1"} or (number(n) in {"LB2", "E14"} and p[1] > 0)))
        dd_pulley60 = pick(lambda t, n, p: t.startswith("A02_") and number(n) == "D20")
        dd_belt = pick(lambda t, n, p: t.startswith("A02_") and number(n) == "D22")
        dd_motor = pick(lambda t, n, p: t.startswith("A02_") and number(n) in {"D21", "D23", "D37", "D38"})
        motor_screws = pick(lambda t, n, p: t.startswith("A02_") and number(n) == "M01")
        # The E07 at the side screw has a different pivot from the two central washers.
        lock = pick(lambda t, n, p: t.startswith("A02_") and
            (number(n) in {"E11", "E12"} or (number(n) == "E07" and p[0] > -20)))
        tensioner = pick(lambda t, n, p: t.startswith("A02_") and
            (number(n) in {"E01", "E02", "E03", "E06", "E09", "E10", "DD-W01"}
             or (number(n) == "E07" and p[0] < -20)))

    # Execute logical multi-stage explosion steps (axis_idx: 0=X, 1=Y, 2=Z)
    steps = [
        # Stage 1: Upper Cabin & Hatch (+Z, then door +X)
        (cabin_floor + cabin_roof + cabin_door, 2, False, 145.0, "01_顶机身与底板整体上提"),
        (cabin_roof + cabin_door,               2, False,  60.0, "02_顶壳体继续上提露出底板"),
        (cabin_door,                            0, False,  95.0, "03_前储物舱门前滑打开"),
        # Stage 2: Monocoque Ring-Frame & 4-Way Magnetic Docks (+Z together, then radial outward!)
        (m6_ring + dock_left + dock_right + dock_front + dock_rear_f + dock_rear_h, 2, False, 90.0, "04_一体化环框与四向磁座上提"),
        (dock_left,                             1, True,  110.0, "05_左磁座水平V槽沿-Y拆出"),
        (dock_right,                            1, False, 110.0, "06_右磁座水平V槽沿+Y拆出"),
        (dock_front,                            0, False, 115.0, "07_前磁座沿+X拆出"),
        (dock_rear_f + dock_rear_h,             0, True,   95.0, "08_后磁座固定叉耳沿-X拆出"),
        (dock_rear_h,                           0, True,   70.0, "09_后摆动磁头继续沿-X脱开"),
        # Stage 3: Electronics & Quick-Swap Battery Drawer
        (batt_drawer,                           2, False,  35.0, "10_快换电池抽屉随电控微升"),
        (batt_drawer,                           0, False, 115.0, "11_L型电池抽屉与6S电池前抽出"),
        (elec_mid + elec_rear,                  2, False,  52.0, "12_主控与电调模块上提"),
        (elec_rear,                             0, True,   45.0, "13_后置电控托盘后移"),
        (elec_mos,                              1, False,  68.0, "14_右侧MOS驱动板沿+Y展开"),
        # Stage 4: Symmetric Left/Right Forks, M4 Brackets & Dual Flywheels (+-Y)
        (fork_left,                             1, True,   45.0, "15_左一体化叉臂沿-Y展开"),
        (fork_right,                            1, False,  45.0, "16_右一体化叉臂沿+Y展开"),
        (m4_left,                               1, True,   90.0, "17_左M4托架与三明治螺钉沿-Y展开"),
        (m4_right,                              1, False,  90.0, "18_右M4托架与三明治螺钉沿+Y展开"),
        (fly_left,                              1, True,  145.0, "19_左惯性飞轮与斜置同步带沿-Y展开"),
        (fly_right,                             1, False, 145.0, "20_右惯性飞轮与斜置同步带沿+Y展开"),
        # Stage 5: Fore/Aft Bridges, M6C12 & Encoder
        (m3_front,                              0, False,  60.0, "21_M3前跨桥与主动中间轴沿+X展开"),
        (m2_rear + m2_enc_cap,                  0, True,   75.0, "22_M2后桥与M6C12电机沿-X展开"),
        (m2_enc_cap,                            0, True,   60.0, "23_MKS驱动与后压框后移" if mad else "23_外置编码器与防尘尾盖继续后移"),
        # Stage 6: Wheel & DD9015 Drive (-Z)
        (wheel_all + dd_pulley60,               2, True,   95.0, "24_滚动轮总成与60T带轮沿-Z下拆"),
        (dd_belt,                               2, True,   42.0, "25_滚动轮同步带下移露出"),
        (dd_belt + dd_pulley60,                 1, True,   30.0, "26_滚轮传动带与60T带轮微左移"),
        (dd_motor,                              1, False,  22.0, "27_DD9015传动组件沿+Y展开"),
    ]

    if fixed_drive:
        steps.extend([
            (motor_screws, 1, False, 85.0, "28_电机安装螺钉沿+Y展开"),
            (lock, 1, True, 103.0, "29_双六角锁片与侧螺钉沿-Y展开"),
            (tensioner, 1, True, 72.0, "30_张紧轮与中心紧固件沿-Y展开"),
        ])
    if codes("MF-055B"):
        # Keep the back-lock screw, threaded inserts and P34 magnet in the seat.
        seat = {"MF-054B", "MF-055B", "MF-057B", "P34-A", "P34-B",
                "P34-C", "M3-INS", "M4-08", "M4-10"}
        groups = (
            (dock_left, 1, True, "31_左磁座与连杆分离"),
            (dock_right, 1, False, "32_右磁座与连杆分离"),
            (dock_front, 0, False, "33_前磁座与连杆分离"),
            (dock_rear_h, 0, True, "34_后磁座与摆动连杆分离"),
        )
        for group, axis, reverse, label in groups:
            cartridge = [c for c in group if number(by_id[id(c)]) in seat]
            if len(cartridge) != 7:
                raise RuntimeError(f"{label}: expected seven components")
            steps.append((cartridge, axis, reverse, 38., label))

    if mad:
        steps.extend([
            (guard + bolts, 0, True, 40., "35_后压框与护笼脱离驱动板"),
            (bolts, 0, True, 25., "36_四角M3锁紧螺钉抽出"),
            (motor, 0, True, 45., "37_MAD电机从跨桥后方退出"),
        ])

    if codes("M7G"):
        # Use the secured assembly's real disassembly directions. The later
        # offsets fan the assemblies apart for inspection, not motion planning.
        gate, screws = codes("M7G"), codes("M7S")
        drawer = codes("MF-023", "MF-040", "M7P", "M7B", "M7L")
        deck = pick(lambda t,n,p: t.startswith("A07_"))
        frame_hardware = codes("M7K","M7T","M6DB","M6FS","M6FB","IMUC","IMUP",
                               "IMUS","MF-045","AXP","AXS","AXB")
        pi = codes("MF-042","MF-046","PIAD","PIST")
        can = codes("CAN","CANL","CANU","CANS","CANW")
        pdb = codes("PDB","PDC","PDF","PDS","PDW","PDBS")
        buck = codes("BUCK","BUCL","BUCU","BUCS","BUCW","FAN")
        cables = codes("WHB","WHP","WHM","CON")
        if direct:
            frame_hardware += codes("M7I", "PDBI", "IMUI")
            # The four fork inserts remain in their respective L02 / R02 seats.
            frame_hardware = [c for c in frame_hardware if number(by_id[id(c)]) != "M6FB"]
            fork_inserts = [(c, c.GetBox(False, False)) for c in codes("M6FB")]
            assert len(fork_inserts) == 4
            for c, bounds in fork_inserts:
                steps[14 if bounds[1] + bounds[4] < 0 else 15][0].append(c)
            can += codes("CANI")
            buck += codes("BUCI")
        if len(screws)!=4 or len(gate)!=1 or len(deck)!=9 or len(drawer)!=(4 if direct else 6):
            raise RuntimeError("Incomplete secured M7 or deck")
        # 'steps' contains the original lists by reference for simple groups.
        steps[3][0].extend(frame_hardware)
        steps[14][0].extend(codes("LB1L"))
        rear_fix = codes("M2R")
        pcb_fix = codes("M2S","M2W","M2N")
        steps[21][0].extend(pcb_fix + rear_fix + codes("M2P","M2O"))
        steps[22][0].extend(pcb_fix)
        steps[-1][0].extend(rear_fix)
        steps[9:14] = [
            (pi, 1, False, 85., "主控与MAG4右移"),
            (can, 1, True, 88., "CANable左移"),
            (pdb, 1, True, 150., "分电板与紧固件左移"),
            (buck, 0, True, 138., "降压模块后移"),
            (cables, 2, False, 48., "线束与插头参考上移"),
        ]
        if direct:
            nuts, bolts, rails = codes("PIN"), codes("PIS"), codes("RA")
            if tuple(map(len, (nuts, bolts, rails, pi))) != (4, 4, 2, 2):
                raise RuntimeError("Incomplete through-bolt stack")
            # Move the right fork first. Fan the stack from the nut side to
            # the screw-head side. These offsets are for viewing, not a tool path.
            steps.pop(9)
            right_fork = steps[14][0]
            outer = [c for c in right_fork if number(by_id[id(c)]) in {"R02", "M6FB"}]
            assert len(outer) == 3
            stack = nuts + pi + rails + bolts
            right_fork.extend(stack)
            steps[15:15] = [
                (stack + outer, 1, False, 38., "右叉外板与主控组件移出"),
                (pi + rails + outer + bolts, 1, False, 22., "露出四枚主控螺母"),
                (rails + codes("MF-046") + outer + bolts, 1, False, 22., "分离树莓派与开口边梁"),
                (codes("MF-046") + outer + bolts, 1, False, 21., "分离边梁与MAG4"),
                (outer + bolts, 1, False, 25., "分离MAG4与右叉座"),
                (bolts, 1, False, 43., "抽出四根主控贯穿螺钉"),
            ]
        steps[:3] = [
            (screws, 0, False, 36., "拆出四颗挡板螺钉"),
            (gate, 0, False, 10., "挡板前移10"),
            (gate + screws, 2, True, 40., "挡板下移40脱离线束"),
            (gate + screws, 2, True, 48., "移开挡板"),
            (drawer, 0, False, 135., "托盘与电池前抽135"),
            (deck, 2, False, 165., "顶板与四角紧固件上提"),
        ]
        # The legacy labels include the old sequence number.
        steps = [(*args, f"{i:02d}_{label[3:] if label[:2].isdigit() else label}")
                 for i, (*args, label) in enumerate(steps, 1)]

    covered = {by_id[id(c)] for comps, *_ in steps for c in comps}
    missing = [name for _, _, name, _ in named if name not in covered]
    if missing:
        raise RuntimeError(f"Unassigned parts in exploded view: {missing}")

    added = 0
    for comps, axis_idx, rev, dist_mm, label in steps:
        if _add_step(doc, cfg, sel_data, comps, axis_idx, rev, dist_mm, label):
            added += 1

    return added


def add_exploded_view(asm_path: Path = MASTER_ASM, export_preview: bool = False) -> None:
    asm_path = asm_path.resolve()
    sw = win32com.client.DispatchEx("SldWorks.Application")
    if sw.GetDocumentCount:
        raise RuntimeError("Expected an empty SolidWorks session")
    sw.Visible = export_preview
    sw.UserControl = False
    try:
        doc = sw.OpenDoc(str(asm_path), 2)
        if doc is None:
            raise RuntimeError(f"Failed to open assembly: {asm_path}")

        cfg = doc.GetActiveConfiguration
        added = rebuild_steps(doc)
        view_name = doc.GetExplodedViewNames2(cfg.Name)[0]
        # Save only the parent with the exploded view collapsed.
        doc.ShowExploded2(False, view_name)
        if not doc.ForceRebuild3(True):
            raise RuntimeError("Assembly rebuild failed")
        err = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        warn = win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)
        if not doc.Save3(1, err, warn) or err.value:
            raise RuntimeError(f"Save3 failed (err={err.value}, warning={warn.value})")
        print(f"[OK] Saved {added}-step symmetric Exploded View to {asm_path} (steps={int(cfg.GetNumberOfExplodeSteps)})", flush=True)

        if export_preview:
            PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
            doc.ShowExploded2(True, view_name)
            doc.ForceRebuild3(False)
            # Rear-3/4 Z-up camera (matching studio_exploded_rear.png!)
            _set_z_up_camera(doc, azim_deg=-138.0, elev_deg=18.0)
            rear_png = str((PREVIEW_DIR / "sw_exploded_rear.png").resolve())
            doc.SaveAs3(rear_png, 0, 2)
            # Front-3/4 Z-up camera (matching studio_exploded_front.png!)
            _set_z_up_camera(doc, azim_deg=40.0, elev_deg=18.0)
            front_png = str((PREVIEW_DIR / "sw_exploded_front.png").resolve())
            doc.SaveAs3(front_png, 0, 2)
            print(f"  [OK] Exported Z-up previews: {front_png}, {rear_png}", flush=True)

        sw.CloseDoc(doc.GetTitle)
    finally:
        try:
            sw.ExitApp()
        except Exception:
            pass


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--preview", action="store_true")
    args = ap.parse_args()
    add_exploded_view(export_preview=args.preview)
