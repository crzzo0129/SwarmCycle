"""The assembly consumes one master for each distinct manufactured part."""
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[5]
OUT = ROOT/"hardware/solidworks/分体磁座_R1B"
SOURCE = Path(__file__).resolve().parents[1]
STRUCT = "01_连杆与磁座"
HINGE = "02_后座铰链"
BOUGHT = "03_磁铁与紧固件"
WIRES = "04_走线参考"
LONG = "05_留线20mm参考"
REF = "06_车架与端子参考"
ASSY = "07_装配参考"

@dataclass(frozen=True)
class PartInfo:
    key: str
    name: str
    folder: str
    qty: int
    detail: str
    color: str
    target: str
    change: float
    bodies: int = 1

    @property
    def stem(self):
        return self.key+"_"+self.name

    @property
    def path(self):
        return Path(self.folder)/(self.stem+".SLDPRT")


def flag(k,n,qty,detail,tar,delta,seat=False):
    return PartInfo(k,n,STRUCT,qty,detail,"#D99256" if seat else "#538DA4",tar,delta)


def main_parts():
    arm = "根部弯曲半径@路径_双圆弧相切过渡"
    cap = "磁铁配合径@截面_磁铁安装腔"
    return [
        flag("MF-056B","后固定叉及下引线道",1,"基准为后法兰面，双耳同轴。下引弯道在上视基准面。","下弯半径@路径_后叉下引弯道",.1),
        flag("MF-057A","后摆动连杆",1,"以铰轴为原点。上下耳让位与腹板高度联动。","孔径@截面_可换衬套座孔",.05),
        flag("MF-057B","后磁座与公锥",1,"分型面为原点。两段空间圆弧与护管共用一路径。","垂直下引半径@路径_磁座转向与下引",.05,True),
        flag("MF-055A","前连杆",1,"以车架法兰为起点。双切弧同时控制线道和外侧加强。",arm,.1),
        flag("MF-055B","前磁座与母锥",1,"分型面为原点。母锥角可在切除特征直接调整。",cap,.1,True),
        flag("MF-054A","左右通用连杆",2,"左右共件，右件绕局部 X 翻转 180°。",arm,.1),
        flag("MF-054B","左右通用磁座与双V轨",2,"左右共件，右件绕局部 X 翻转 180°。公母导轨分开修改。",cap,.1,True),
        PartInfo("MF-059B","后座销轴_D6",HINGE,1,"头下平面为原点，杆沿负 Z。挡圈槽可单独压缩。打印仅限无载试装。","#9AA9B6","销杆直径@截面_销头与销杆",.05),
        PartInfo("MF-058A","后座衬套_内径6.10",HINGE,1,"标准试配。内径 6.10，外径 7.90，长 13，轴向居中。","#D4A65A","内径@截面_衬套同心环",.1),
        PartInfo("MF-058B","后座衬套_内径6.30_备选",HINGE,0,"仅加大内孔，与 MF-058A 二选一。打印仅限无载试装。","#E1BD73","内径@截面_衬套同心环",-.1),
        PartInfo("MF-060R","轴端挡圈包络",HINGE,1,"仅检查卡槽占位。未建开口、爪和弹性变形。","#8796A1","内径@截面_挡圈占位",.02),
        PartInfo("M3-10","分体连接螺钉",BOUGHT,8,"M3×10 简化外形。以头下贴合面为原点。","#91A8BB","头下长度@截面_螺钉头与杆",.1),
        PartInfo("M3-INS","热熔嵌件包络",BOUGHT,8,"外径 4.5，长 5，内孔为螺钉避让包络，未建滚花。","#DEA954","外径@截面_嵌件外形",.05),
        PartInfo("M4-10","前及侧磁铁背锁螺钉",BOUGHT,3,"M4×10 简化外形。以头下贴合面为原点。","#849DAE","头下长度@截面_螺钉头与杆",.1),
        PartInfo("M4-08","后磁铁背锁螺钉",BOUGHT,1,"M4×8 简化外形。以头下贴合面为原点。","#849DAE","头下长度@截面_螺钉头与杆",.1),
        PartInfo("M4-FL","法兰安装螺钉包络",BOUGHT,16,"M4×12 内六角圆柱头，头径 7，头高 4。","#879FB1","头下长度@截面_螺钉头与杆",.1),
        PartInfo("P34-A","电磁铁杯体",BOUGHT,4,"P34-18 外购件包络。杯体、磁极和隔磁环共用背面原点。","#454F5B","外径@截面_吸盘杯体",.1),
        PartInfo("P34-B","电磁铁内外磁极",BOUGHT,4,"原模型同一零件的两块不连通磁极。","#BCC7CF","内径@截面_外磁极",-.1,2),
        PartInfo("P34-C","电磁铁隔磁环",BOUGHT,4,"隔磁环厚 1.10，端面后退 0.30。","#5A4541","内径@截面_隔磁环",.05),
    ]


def build_solid(p, key):
    from . import mechanical as mech
    from .turning import stepped_shank
    from ..arm import M4_HEAD_D, M4_HEAD_H, M4_LENGTH
    calls = {
        "MF-056B":mech.fork, "MF-057A":mech.rear_arm,
        "MF-057B":lambda p:mech.holder(p,"rear"),
        "MF-055A":lambda p:mech.fixed_arm(p,True),
        "MF-055B":lambda p:mech.holder(p,"front"),
        "MF-054A":lambda p:mech.fixed_arm(p,False),
        "MF-054B":lambda p:mech.holder(p,"left"),
        "MF-059B":mech.pin,
        "MF-058A":mech.sleeve, "MF-058B":lambda p:mech.sleeve(p,6.3),
        "MF-060R":lambda p:p.round("Z",-.5,.5,9.2,"挡圈占位",bore=4.9,size="圈厚"),
        "M3-INS":lambda p:p.round("X",0,5,4.5,"嵌件外形",bore=3.06,size="嵌件长"),
        "M3-10":lambda p:stepped_shank(p,3.,10.,5.5,3.),
        "P34-C":lambda p:p.round("X",16.6,17.7,25.2,"隔磁环",bore=20.,size="环厚"),
    }
    if key in M4_LENGTH:
        stepped_shank(p,4.,M4_LENGTH[key],M4_HEAD_D,M4_HEAD_H)
    elif key.startswith("REF-"):
        from . import reference
        reference.build(p,key)
    elif key.startswith("J"):
        from . import wire
        wire.build(p,key)
    elif key=="P34-A":
        p.round("X",0.,16.6,34.,"吸盘杯体",size="壳长")
        p.round("X",-.1,6.5,4.1,"背面盲孔",cut=True)
    elif key=="P34-B":
        p.round("X",16.6,18.,34.,"外磁极",bore=25.2,size="极片厚")
        p.round("X",16.6,18.,20.,"内磁极",merge=False,size="极片厚")
    else:
        calls[key](p)


def catalogue():
    from . import wire
    from . import reference
    return main_parts()+wire.specs()+reference.specs()

