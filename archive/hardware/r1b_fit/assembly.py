"""Independently build the test-fit candidate from immutable R1B and MAG4 STEPs."""
from core import *
from wheel import design as wh
from battery import design as batt
WHEEL_FIT = wh.Fit()

b.GROUPS.pop("deck",None)
b.GROUPS.update({
 "roof": ("齐平顶壳", "#a7bdcf", (0,0,108)),
 "dock": ("四向对接座", "#4c7092", (0,54,10)),
 "rearHead": ("后摆臂", "#5587ae", (-50,0,0)),
 "mag4": ("MAG4 直插板及紧固件", "#21b2a6", (0,80,0)),
 "rack": ("上舱电控尺寸样块", "#e09b45", (0,0,62)),
 "route": ("连接器与布线空间", "#ee7153", (0,39,0)),
 "drawer": ("M7 抽屉及电池样块", "#9592cc", (82,0,0)),
})
def m5(s):
    # Preserve the two 4.5 mm through bores. R2 return at the foot of the relief.
    # Distances to a full-length shank still have to be measured in print.
    for x in (-50,40):
        s=cut(s,box(x,24,242,10,26,7),box(x,22,244,10,3,5),
              cyl((x,24,244),b.X,2,10))
    return cut(s,b.side_plate([(-51,291),(-51,302),(-40,302)],14,8))
def rounded(x,y,w,h,r=2):
    return fuse(box(x+r,y,307,w-2*r,h,6),box(x,y+r,307,w,h-2*r,6),
                *[cyl((u,v,307),b.Z,r,6) for u in (x+r,x+w-r) for v in (y+r,y+h-r)])
# Integral insulated rails with tie slots. All dimensions are fit limits,
# not inferred PCB outlines or screw centres. Units X Y Z in vehicle axes.
rack=[
 ('E1','MKS ODrive MINI',-73,-57,63,58,32,75,'#cf8050'),
 ('E2','5V PD 断电试放位',-4,-60,58,44,22,26,'#389b86'),
 ('E3','USB-CAN',-6,26,42,19,15,12,'#6281be'),
 ('E4','分电及保护件',5,-4,45,22,22,20,'#af7841'),
 ('E5','USB 集线器',-3,51,52,16,16,14,'#4c84a7'),
]
def floor(s):
    # M6 crossmembers at X=±49..56 must stay clear. Check all windows in a
    # separate interference pass. Slotted straps do not define PCB drills.
    for x,y,w,h in [(-42,23,22,17),(-76,18,16,18),(60,21,17,16),(59,-14,16,18),
                    (-78,-19,12,13),(-69,1,10,11)]:
        s=cut(s,rounded(x,y,w,h))
    for _,_,x,y,dx,dy,*rest in rack:
        for u in (x+7,x+dx-11):
            # Keep straps above the plate, away from the crossbars and motor.
            # Two apertures per pair are for trial gauges only.
            rib=box(u,y,312,4,dy,5)
            for v in (y+dy*.25,y+dy*.75):
                rib=cut(rib,box(u-1,v-2.25,311.9,6,4.5,2.3))
            s=fuse(s,rib)
    return s

def prepare(src):
    tray,pack=batt.make(b)
    out=[]
    def add(i,g,n,shape,m,c,note='待称重，工程预算'):
        out.append(Part(i,g,n,shape,m,note,c))
    for p in src:
        i=int(p.id)
        if p.name in wh.REPLACE or i in (99,101,102,103,104,105,106,107,115,116,117,118,119,120):continue
        if i==28:p=p.replace(m5(p.shape),'M5_张紧滑座 R2 让位试件')
        if i==42:p=p.replace(batt.add_retention_holes(b,p.shape),'M6_上框及前抽屉防转螺母座')
        if i==43:
            p=p.replace(tray,'M7_宽抽屉与双止挡耳')
            p.group='drawer'
        if i==98:
            p=Part('98','drawer','Tattu 6S 120C 上限量规 80×40×40',pack,208,'单块标称，第二块作轮换','#8474b0')
        if i==108:
            # Dedicated IMU datum above the centre, adhesive thickness to verify.
            p=Part('108','rack','IMU 安装区 22×12×9',box(-36,51,312,22,12,9),5,'沿用原预算，安装朝向另校准','#6387ad')
        if i==121:p=p.replace(floor(p.shape),'上舱检修底板与扎带支承')
        if i==100:p.color='#33915b'
        if i==96:p.name='编码器磁铁原设计包络，已购环磁待适配'
        if p.group in ('dock','rearHead','roof'):p.color=b.GROUPS[p.group][1]
        out.append(p)
    for j,(name,s,m) in enumerate(wh.make(b, fit=WHEEL_FIT)):
        note = ('胎冠、胎肩与蜂窝孔为形状估计，胎体和轮辋合并估重' if j==0
                else '已购轮外形候选，孔径、轮轴与轮重待核')
        add('W'+str(j),'wheel',name,s,m,'#33404c' if j==0 else '#a0b1c1',note)
    for j,(name,s) in enumerate(batt.trim_parts(b)):
        add('T'+str(j),'drawer',name,s,[1.5,4.][j],'#d9835e')
    for j,(name,s) in enumerate(batt.retention_parts(b)):
        add('L'+str(j),'frame',name,s,vol(s)*.00785,'#c0c9d3','钢件净体积估重')
    for j,(n,s) in enumerate(leaves(MAG)):
        d=.00185 if j==0 else .00795 if 61<=j<=62 else .00785 if 63<=j<=74 else .0084 if 45<=j<61 and (j-45)%4==0 else .0013 if j in (1,46,50,54,58) else .0025
        c='#048779' if j==0 else '#92a4ba' if j>=45 else '#314250'
        if j>=75:c='#df7a53' if j%2 else '#15202b'
        add('A'+str(j),'mag4',n,s,vol(s)*d,c,'按几何体积与分组密度粗估，未称重')
    assert j==84
    add('P1','electronics','主动散热器限高 15',box(-41.8,28.8,253.5,63.6,15,42.5),19,'#85a6b2')
    add('P2','electronics','GPIO 针座',box(-35.4,28.8,247.96,50.8,2.5,5.08),1,'#303945')
    add('P3','electronics','USB 与网口限高 18.8',box(23.5,28.8,248,22,18.8,53),3,'#92a8b2')
    add('P4','electronics','Pi 供电与低矮接口',box(-35.5,28.8,296.1,50,7.5,8.5),1,'#8597b2')
    for k,n,x,y,w,h,z,m,c in rack:
        add(k,'rack',n+' 检查包络',box(x,y,317,w,h,z),m,c)
    # Red gauges represent space claims. Harness lump mass is counted once.
    for i,(name,xyz) in enumerate([
        ('USB-C 弯头限位 16×10×14',(-39.3,26.5,304.6,16,10,14)),
        ('中排 USB 弯头区',(45.5,30,267.8,20,16,13)),
        ('USB 线束上行',(61,25,280.8,9,9,43.2)),
        ('MAG4 汇线转接区',(-74,22,253,12,12,66)),
        ('6S 线束上行',(62,-11,271,10,11,52)),
        ('MAG4 侧出线段余量',(-72,45.8,254,13.5,2.1,44)),
        ('MAG4 线束在纵筋下转向',(-72,34,262,9,11.8,19)),
        ('飞轮三相线后舱垂向通道',(-76,-17,242,8,9,74)),
        ('编码器 SPI 后舱垂向通道',(-67,3,242,6,7,74)),
    ]):
        add('C'+str(i),'route',name,box(*xyz),0,'#e46d4c','接插件或局部通道量规，线材计入总预算')
    assert len({p.id for p in out})==len(out)
    return out

def inspect_pair(parts):
    from itertools import combinations
    return [(p.id,q.id,round(v,6)) for p,q in combinations(parts,2)
        if (v:=common(p.shape,q.shape))>1e-5]
if __name__=='__main__':
    pp=prepare(source())
    print('parts',len(pp),flush=True)
    print('invalid',[(p.id,p.name) for p in pp if not b.BRepCheck_Analyzer(p.shape).IsValid()],flush=True)
    print('interferences',inspect_pair(pp),flush=True)
