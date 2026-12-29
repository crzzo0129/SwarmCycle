"""Generate a separate trial print set from the final, installed assembly.

The source STEP contains *installed* insert envelopes. Restore the annular
stock at each one before meshing its printed parent. Pilot dimensions are
trial values to adjust to the actual part and process, all units in mm.
"""
from collections import Counter, defaultdict
import math
from pathlib import Path
import tempfile

from .reference import c, printable, clean, valid
from . import battery, fittings as f

b = c.b
OUT = Path(__file__).resolve().parents[2] / 'solidworks' / '整车' / '打印'
# Installed OD -> trial pilot diameter. Keep product and coupon in sync.
PILOT = {3.2:3.0, 3.8:3.5, 4.2:3.9, 4.5:4.0, 6.0:5.5}
# Code / description / assembly leaf / vehicle face against the build plate
PARTS = (
    ('RB-M6','MF-022一体环框', f.RIM, '+Z'),
    ('RB-L02','左叉', 'L02', '-Y'),
    ('RB-R02','右叉', 'R02', '+Y'),
    ('RB-M7','敞口电池托盘', battery.TRAY, '-X'),
    ('RB-M7G','电池前挡板', f.GATE, '+X'),
    ('RB-RA','树莓派边梁_打印两件', 'Edge rail lower', '+Y'),
    ('RB-CANL','CANable下座', 'CAN cradle bottom', '-Z'),
    ('RB-CANU','CANable上座', 'CAN cradle top', '+Z'),
    ('RB-BUCL','降压板下座', 'PD lower cradle', '-Z'),
    ('RB-BUCU','降压板上座', 'PD upper keeper', '+Z'),
    ('RB-IMUC','IMU预留座', 'IMU pocket', '-Z'),
)


def rotate(g, axis, angle, centre=(0,0,0)):
    tr = b.gp_Trsf()
    tr.SetRotation(b.gp_Ax1(b.gp_Pnt(*centre), b.gp_Dir(*axis)), math.radians(angle))
    return b.BRepBuilderAPI_Transform(g, tr, True).Shape()


def orient(g, bed):
    if bed=='-Z':
        return g
    return rotate(g,*{'+Z':(b.X,180), '-X':(b.Y,-90), '+X':(b.Y,90),
                       '-Y':(b.X,90), '+Y':(b.X,-90)}[bed])


def parent(name, mid):
    if name.startswith(('Battery insert ', 'PDB insert ', 'Aux M3 threaded bush ',
                        'Dock M4 threaded bush ')):
        return f.RIM
    if name.startswith('Fork M3 threaded bush '):
        return 'L02' if mid[1]<0 else 'R02'
    if name.startswith('CAN insert '):
        return 'CAN cradle '+('bottom' if ' bottom ' in name else 'top')
    if name.startswith('PD insert '):
        return 'PD lower cradle' if ' lower ' in name else 'PD upper keeper'
    if name.startswith('IMU insert '):
        return 'IMU pocket'


def pilot_shapes(items):
    # Distinct axial length and two equal transverse diameters fix the axis.
    # Use positions from the actual placed inserts, not a second hole list.
    rings = defaultdict(list)
    totals = Counter()
    for k,g in items.items():
        if ' insert M' not in k and ' threaded bush ' not in k:
            continue
        limits = c.bb(g)
        mid = [round((limits[i]+limits[i+3])/2,6) for i in range(3)]
        owner = parent(k,mid)
        if owner is None:
            continue
        dims = [round(limits[i+3]-limits[i],5) for i in range(3)]
        j, = [i for i,t in enumerate(dims) if dims.count(t)==1]
        od, depth = dims[(j+1)%3], dims[j]
        pilot = PILOT[od]
        assert 0 < pilot < od and c.distance(g,items[owner])<1e-5, (k,owner)
        totals[od] += 1
        base = mid.copy()
        base[j] = round(limits[j],6)
        axis = (b.X,b.Y,b.Z)[j]
        rings[owner].append(b.ring(base,axis,od/2,pilot/2,depth))
    assert totals == {3.2:8,3.8:6,4.2:6,4.5:4,6.:16}, totals
    for code, title, name, bed in PARTS:
        part = items[name]
        pads = rings.get(name,[])
        if pads:
            # All collars are disjoint. Fuse in a single operation per body.
            expected = c.vol(part) + sum(map(c.vol,pads))
            part = clean(c.fuse(part,b.compound(pads)))
            assert abs(c.vol(part)-expected)<.001, (name,expected,c.vol(part))
        assert valid(part), name
        yield code, title, orient(part,bed), bed, len(pads)


def coupon():
    # Top-left clipped corner indexes columns and rows without tiny embossing.
    g = b.prism([(0,0,0),(55,0,0),(55,33,0),(4,33,0),(0,29,0)],(0,0,8))
    drills = [c.cyl((5.5+11*i,y,-1),b.Z,(pilot+delta)/2,10)
              for i,pilot in enumerate(PILOT.values())
              for y,delta in ((27.5,-.1),(16.5,0),(5.5,.1))]
    return c.cut(g,b.compound(drills))


def write(items):
    """Export the vehicle parts and coupon. Do not alter assembly geometry."""
    lower = rotate(items['Edge rail lower'],b.Y,180,(-10,0,275))
    upper = items['Edge rail upper']
    assert abs(c.vol(lower)+c.vol(upper)-2*c.common(lower,upper))<1.e-4
    report = {}
    shapes = list(pilot_shapes(items))
    shapes.append(('RB-TEST','热熔底孔试片',coupon(),'-Z',0))
    # Stage files under ASCII names so STL writers need no Unicode support.
    with tempfile.TemporaryDirectory() as directory:
        targets = {}
        for code,title,g,bed,seats in shapes:
            assert valid(g), code
            path = Path(directory)/(code+'.stl')
            details = printable(path,g)
            limits = c.bb(g)
            name = f'{code}_{title}.stl'
            targets[name] = path
            report[code] = dict(file=name,quantity=2 if code=='RB-RA' else 1,
                                solids=1,vehicle_bed=bed,seats=seats,
                                size_mm=[round(limits[i+3]-limits[i],3) for i in range(3)],
                                **details)
        assert sum(k['seats'] for k in report.values())==40
        OUT.mkdir(exist_ok=True,parents=True)
        for name,path in targets.items():
            (OUT/name).write_bytes(path.read_bytes())
        (OUT/'打印说明.md').write_text(notes(report),encoding='utf8')
    return report


def notes(report):
    rows = []
    for code, part in report.items():
        size = ' × '.join(f'{v:g}' for v in part['size_mm'])
        name = part['file']
        bed = part['vehicle_bed'] if code!='RB-TEST' else '平放'
        rows.append(f"| [{name}](./{name}) | {part['quantity']} | {size} | {bed} | {part['seats']} |")
    specs = [
        ('M2', 3.2, '2.5', '分电板 4、降压夹 4'),
        ('M2.5', 3.8, '4', 'CANable 夹 4、IMU 座 2'),
        ('M3', 4.2, '6 或 6.2', '环框横梁 2、左右叉 4'),
        ('M3', 4.5, '4', '前挡板对应环框座 4'),
        ('M4', 6., '5', '环框四面 16'),
    ]
    table = []
    for thread,od,length,where in specs:
        pilot = PILOT[od]
        ds = ' / '.join(f'{pilot+d:.1f}' for d in (-.1,0,.1))
        table.append(f"| {thread} | Ø{od:.1f} × {length} | {where} | Ø{pilot:.1f} | {ds} |")
    return """# SwarmCycle · 打印与试配

[整车打印清单](../整车打印清单.csv)列出本目录内全部 **37 个 STL**。其中 32 种按装车用量共 36 件，另外 4 种仅供几何试配、1 种是热熔底孔试片。STL 单位为 mm，切片缩放 100%。先核对型号、用量、支撑和成型范围。

| 位置 | 取件说明 |
|---|---|
| 本目录 | 电子舱零件 11 种共 12 件，另有 [M2A 主跨桥](./M2A_M4孔深8mm_原打印朝向.stl) 1 件（M4 孔深 8 mm）和 [RB-TEST 试片](./RB-TEST_热熔底孔试片.stl)。分电板底座与 [RB-M6 环框](./RB-M6_MF-022一体环框.stl)一体打印。 |
| [01 传动与支承](./01_传动与支承/) | 偏心套、滚套、调节头、锁片、左外支承和右电机座各 1 件。 |
| [02 车架与安装件](./02_车架与安装件/) | AXP 线束板、[M2B 护笼](./02_车架与安装件/M2B_护笼_AUX圆角让位.stl)、MF-019 前跨桥、MF-020L 和 MF-020R 各 1 件，MF-020A 后托架 2 件。 |
| [03 磁座与铰链](./03_磁座与铰链/) | MF-054A 侧连杆和 MF-054B 侧磁座各 2 件，其余各 1 件。后座用内径 6.10 mm 的 MF-058A。 |
| [04 仅几何试配](./04_仅几何试配/) | D37 法兰、MF-034 联轴件、MF-047 顶板和 MF-059B 销轴只用于核对尺寸及间隙。 |

[左右叉与四个夹座排盘](./RB-R02_右叉.3mf)已包含 RB-L02、RB-R02、RB-CANL、RB-CANU、RB-BUCL、RB-BUCU。使用此盘时从单件任务中扣除这六件。按实际打印机和耗材重新切片。

**先试孔，再打印大件。** 总装 STEP 展示装好螺套的状态，打印件在 40 个螺套位置补回了塑料环。下表的孔径是打样起点。按所购螺套图纸核对外径、有效长度、引孔深度和推荐孔径，再用同材料、同打印配置试装。螺钉拧入金属螺套或独立螺母，塑料上无打印螺纹。

## 底孔试片

从上方看试片，把切掉一角的位置放在左上。五列从左到右按下表排列，每列从上到下依次为小 0.1、标称试孔、大 0.1。试片是竖直通孔，仅用于筛选孔径。实际横孔、盲孔及薄壁座要按对应方向另做局部试配。改变孔径时可修改生成脚本 prints.py 的 PILOT 并重新导出，避免整体缩放导致孔距变化。

| 螺纹 | 装配外径 × 长度 | 所在位置及数量 | 当前试孔 | 试片三档 |
|---|---|---|---|---|
""" + '\n'.join(table) + """

## 电子舱零件与试片

“贴床面”按总装坐标表示，STL 已作对应旋转。切片时可根据支撑和强度要求调整摆放。两块叉板长度均为 240 mm，需留出裙边或辅助边的空间。

| 文件 | 件数 | 摆放后 X × Y × Z | 贴床面 | 螺套位 |
|---|---:|---|---|---:|
""" + '\n'.join(rows) + """

## CANable V1.0 夹座

按图中 54.5 × 15.5 mm 的 PCB、含绿色端子总长 63.5 mm 设计。[RB-CANL 下座](./RB-CANL_CANable下座.stl)和 [RB-CANU 上座](./RB-CANU_CANable上座.stl)各取 1 件，成对使用。已经打印左右叉和降压夹座的，只需补打这两件。六件 3MF 已更新，使用前重新切片。单独使用 STL 时以平整的大面贴床。

- 两端挡耳内距 55.0 mm，合拢后板宽方向净距 15.9 mm。绿色端子留在长下座的挡耳外侧，USB-C 朝车头。端子和 USB-C 都不承受夹紧力。
- 先在叉板外试夹，检查夹爪是否落在完整板边，避开四个缺口、焊点和元件。沿用板厚 1.6 mm 的假设。夹槽厚度方向净距 2.10 mm，元件面与背面分别按 0.20 和 0.15 mm 衬片预留，装入后的名义余量 0.15 mm。
- 确认插头能插到底、端子可拆、板子不弯曲后，再用原有四颗 M2.5 × 8 圆柱头螺钉锁入座内热熔螺套。无须在 PCB 或左叉上另钻孔。

## 58 × 44 mm 带壳降压模块

降压模块若仍用旧的 59 mm 预留尺寸，仅此处需重打 [RB-BUCL 长下夹](./RB-BUCL_降压板下座.stl) 1 件。[RB-BUCU 短上夹](./RB-BUCU_降压板上座.stl)和环框继续沿用。绿色输入端为定位基准，USB 输出端挡耳内移 1 mm。长夹外长 62.4 mm，挡耳净距 58.4 mm。打印后在两挡耳内侧平面之间量取净距，装入背壳后检查两端余量、卡唇和插头。保留无孔背壳，PCB 上的四个 M3 孔不参与夹座固定。

若只更新降压模块的夹座，在六件排盘中单选 RB-BUCL 并重新切片。

## 装配要点

- **主控**　RB-RA 打印两件。相对下梁，把另一件绕车辆 Y 轴旋转 180° 后装到上排。两排开口均朝板中心。四个原有安装孔各用一颗 M2.5 × 30 圆柱头螺钉和一颗 M2.5 螺母。在右叉装车前，先从叉板外侧穿入螺钉，在树莓派背面装螺母。
- **电池托盘**　RB-M7 背板贴床，敞口朝上，局部外缘从热床起支撑。检查右侧 0.8 至 1.0 mm 薄壁、上挡唇及导轨是否连续，清掉导轨和线槽毛刺。先空载试滑，确认能插到底，再试装 38 × 77.4 × 38.5 mm 电池和 1 mm 软垫。上方名义余量 0.45 mm，左右分别为 0.25 和 0.30 mm，过紧时停止试装，核对包膜和出线处实际尺寸。
- **换电**　断电并分离接插件，扶住托盘与电池。卸下前挡板四颗 M3 × 8 圆柱头螺钉，让线束从挡板开槽顺出。向前沿 +X 抽出托盘，出仓后将电池连垫从同一敞口滑出。装回时主线和平衡线经左侧开槽朝前，避开挡板受力面，确认不夹线再锁四角。挡板负责封住前端，打开挡板后要托住电池。
- **线束实配**　调整走线后，主线 A 到 MKS 电源线的组合极限余量约为 0.82 mm，主线 B 到该线的局部余量约为 0.57 mm。线根到环框仅 0.45 mm。核验每根线的实际走向、弯折与插头，并在断电状态下全行程试抽。发现接触先调整走线。当前检查只覆盖建模的线根和直线运动，不包含插头、电池鼓胀、振动或打印偏差。
"""

