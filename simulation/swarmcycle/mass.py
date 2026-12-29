"""SwarmCycle mass per STEP occurrence. Units are mm³, g and g/cm³.

See mass.md for the sources and the boundaries of each assembly budget.
"""

from math import isfinite


# Each number applies to ONE occurrence, even when the CAD part contains
# several solids. Motors already include their rotating assemblies.
_WHEEL_G = 830.0
_COUPLER_G = 69.6
_TIRE_SHARE = 0.57
_FLYWHEEL_G = 220.0
_HUB_AND_LOCKS_G = 17.44
_HARNESS_G = 65.0

_FIXED = {
    "D23": (534.0, "DD9015-1 标称，含驱控和转子"),
    "M2C": (277.0, "MAD M6C12 IPE 150KV，按 V3 标称，含转子"),
    "W01": ((_WHEEL_G - _COUPLER_G) * _TIRE_SHARE, "主轮扣除联轴器后分给胎体"),
    "W02": ((_WHEEL_G - _COUPLER_G) * (1 - _TIRE_SHARE), "主轮扣除联轴器后分给轮辋"),
    "W03": (_COUPLER_G, "原装联轴器，已计入主轮总预算"),
    "MF-028": (_FLYWHEEL_G - _HUB_AND_LOCKS_G, "单侧三辐条盘扣除轮毂与锁紧件"),
    "MF-029": (_HUB_AND_LOCKS_G, "单侧轮毂与锁紧件合计"),
    "MF-007": (20.05, "6001-2RS 内外圈与密封件合计估算"),
    **dict.fromkeys(("MF-014", "D39", "E03"), (11.45, "6900-2RS 内外圈与密封件合计估算")),
    "P34-A": (75.0, "单只电磁铁杯体预算"),
    "P34-B": (7.5, "单只电磁铁内外磁极合计预算"),
    "P34-C": (0.5, "单只电磁铁隔磁环预算"),
    "MF-040": (208.0, "单块 Tattu 6S 1300 mAh 标称，含自带引线"),
    "MF-042": (70.0, "Pi 5、板载接口和主动散热器合计预算"),
    "MF-045": (9.0, "独立 IMU 按试装预算假设已安装"),
    "MF-046": (16.97, "MAG4 Rev B 板体、元器件和板载端子估算"),
    "M2E": (75.0, "MKS ODrive Mini 预算"),
    "PDB": (20.0, "分电板预算"),
    "RB-BUCK": (26.0, "降压模块预算，含背壳"),
    "RB-CAN": (12.0, "CANable 模块预算"),
    "RB-WHB": (_HARNESS_G * 0.28, "线束预算的 28%，总线与电池侧车内走线"),
    "RB-WHP": (_HARNESS_G * 0.61, "线束预算的 61%，分电板四路供电"),
    "WHM": (_HARNESS_G * 0.11, "线束预算的 11%，四路电磁铁引线"),
    "FAN": (0.0, "仅进风净空，风扇计入 MF-042"),
    "RB-CON": (0.0, "插头预留，线端接头计入线束"),
    "M7L": (0.0, "电池出线根部，计入 MF-040"),
}

# Sets of part codes share a material model. Holes, slots and bores are
# already absent from the B-rep volumes. Do not subtract them a second time.
_MATERIALS = (
    (0.83, "打印件等效", """
        AXP E01 E02 E10 E11 L01 M2A M2B MF-019 MF-020A MF-020L MF-020R
        MF-054A MF-054B MF-055A MF-055B MF-056B MF-057A MF-057B MF-058A R01
        RB-BUCL RB-BUCU RB-CANL RB-CANU RB-IMUC RB-L02 RB-M6 RB-M7 RB-M7G RB-R02 RB-RA
    """),
    (0.91, "储物底板等效", "MF-047"),
    (2.70, "铝合金", "D20 D21 D37 MF-008 MF-034 MF-036 MF-037 RB-M2D W06 W07"),
    (7.85, "钢", """
        AXS D38 DD-W01 E06 E07 E09 E12 E14 E32 LB1 LB1L LB2 M01 M2P
        M3-10 M4-08 M4-10 M6FS MF-005 MF-006 MF-020K MF-025N MF-025S MF-025W
        MF-026 MF-027 MF-030 MF-035 MF-059B RB-BUCS RB-CANS RB-IMUS RB-M2N
        RB-M2S RB-M7S RB-PDBS RB-PIN RB-PIS RB1 W04 W05
    """),
    (7.85, "量规或包络按钢紧固件近似", "M2O M2R M4-FL MF-060R"),
    (8.40, "黄铜螺套按带孔包络近似", """
        AXB M2F M3-INS M6DB M6FB RB-BUCI RB-CANI RB-IMUI RB-M7I RB-PDBI
    """),
    (5.70, "KP08 座体、轴承和紧定件等效", "MF-025K"),
    (1.12, "同步带等效橡胶", "D22 MF-038b MF-038c"),
    (1.10, "软垫及绝缘衬片等效", "BUCW IMUP M2W M7P PDW RB-CANW"),
)

_DENSITY = {
    code: (density, label)
    for density, label, codes in _MATERIALS
    for code in codes.split()
}


def estimate(code: str, volume_mm3: float) -> tuple[float, str]:
    """Return mass in grams and its basis. Unknown hardware requires review."""
    if code in _FIXED:
        return _FIXED[code]
    density, label = _DENSITY[code]
    if not isfinite(volume_mm3) or volume_mm3 <= 0:
        raise ValueError(f"{code}: invalid STEP volume {volume_mm3!r} mm³")
    return volume_mm3 * density / 1000, f"{label}，按 STEP 净体积 × {density:.2f} g/cm³"
