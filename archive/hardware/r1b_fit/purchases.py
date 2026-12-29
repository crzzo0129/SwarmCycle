"""Single-unit planning BOM. Preserve screenshots as evidence, not as a claim of receipt."""
from pathlib import Path
import csv,json
from html import escape
D=Path(__file__).resolve().parent
B=D.parent/'bom'
# id, display spec, issued quantity, unit, order state, allocation, caveat
orders=[
('01','HTD 273 同步带',10,'条','已发货','B02','规格行疑为 273-3M-9。到货验 91 齿、3 mm 节距、9 mm 宽。'),
('02','麦高迪 459 同步带',2,'条','已发货','B01','按 459-3M-9 留用，验 153 齿及实宽。'),
('03','20T 第一批，疑 Ø10 AF',2,'件','卖家已发货','B04','优先配主轮，测两挡边及凸台总厚。与第二批分开收。'),
('04a','40T，疑 Ø8 宽 11 BF',1,'件','已发货','B03','仅见 1 件。核孔径、齿宽、总厚、凸台后同款补齐。'),
('04b','20T 第二批，疑 Ø10 宽 11 KF',4,'件','已发货','B08','优先配左右飞轮共用轴。实测锁紧面和节线偏置。'),
('04c','60T，Ø12 AF，标宽 11',2,'件','已发货','B05','CAD 留 11 mm 总宽，商品标宽可能只指齿面。'),
('05','径向编码磁铁，疑 D6 × d2.5 × 1.2',1,'包','交易成功','F_MAG','按包计。实际尺寸、包内个数、充磁方向待核。'),
('06','Makerbase MKS ODRIVE MINI',1,'块','交易成功','F_E02','核 PCB 版本和固件。原电控表中的 VESC 不再列购。'),
('07','朗硕达 LSD-P34/18 DC 24 V',2,'只','交易成功','M01','保留此批先做单对验收，核牙深、极性、温升与释放。'),
('08','朗硕达 LSD-P34/18 DC 24 V',2,'只','交易关闭','M01','已关闭，不计入 07 的数量。'),
('09','ODESC V4.2 56 V',1,'块','交易关闭','F_E03','已关闭，不计入已购驱动。'),
('10','树莓派 5 PD，疑 9–24 V 转 5 V 5 A',1,'块','交易成功','P05T','保留台架。整车电源 P05 另核，不可据此接满电 6S。'),
('11','成品惯性飞轮 Ø100 内孔 8',2,'件','交易成功','F04','验凸台和实重。允许转速、锁紧与动平衡待确认。'),
('12','DD9015-1',1,'台','交易成功','D_E01','核铭牌、安装止口、输出端螺纹与通信协议。'),
('13','Tattu 3.0 6S 1300 mAh 120C XT60',2,'块','交易成功','P01','按一用一备。两块分开测量含热缩膜外形和引线。'),
('14','WHEELTEC 蜂窝主动轮，疑 Ø152',1,'轮','交易成功','W01','图片未显示孔径。留轮，先核轴孔、端面和联轴器。')]
# Differences from the original two tables. Defaults below apply only to retained rows.
override={}
def change(code,title,spec,num,note,unit='件',state='待核尺寸'):
    override[code]=(title,spec,num,unit,note,state)
change('B01','主轮同步带','HTD 459-3M-9，153 齿',1,'按 20T 配 60T，中心距 168.416 mm。','条','保留验收')
change('B02','双飞轮同步带','HTD 273-3M-9，91 齿',2,'两路 20T 配 40T，中心距约 91.00 mm。勿按旧 255 带补买。','条','保留验收')
change('B03','飞轮从动带轮','40T，Ø8，3M，配 9 mm 带',2,'先验 04a。左右各一，按实样补同规格，未核前不加工轴。','件','核样后补')
change('B04','主轮主动带轮','20T，Ø10，3M，总厚目标 11 mm',1,'先试 03。必须量全宽和锁紧面，碰法兰则重排轴向位置。')
change('B05','主轮从动带轮','60T，Ø12，3M，总厚目标 11 mm',1,'验键槽与挡边，不能按商品标宽直接放行。')
change('B08','飞轮主动带轮','20T，Ø10，3M，共用轴用 2 件',2,'先试 04b。两侧带线应分别对准 40T，勿重复分配 03。')
change('B07','轮毂键','4 × 4 × 16 候选',1,'按实物槽、止口和有效夹紧段重定。')
change('W01','轮趣蜂窝主动轮','Ø152 × 46 候选，凸台朝 +Y',1,'联轴器孔径不可从截图确认。B 方案仅替换轮端法兰。','轮','保留验收')
change('W04','贯通轮轴','Ø12 × 130 双键槽试配',1,'轮辋中心与轴孔通过后再加工。')
change('W09','内隔套组','Ø12 孔，A 案长 6 / 12.1 mm 各一',2,'实测承压面重算。与 W07 两只外端隔套分开。')
change('D03','M5 及独立外支承','新滑座与旧版外支承各一',2,'先试印 M5，单独核强度和预紧。','件','试印')
change('F05','飞轮夹紧轴环','Ø8 孔，参考 Ø18 × 9',6,'每根从动轴 3 只，核锁紧孔、动间隙。')
change('F07','可调飞轮轴承座','4 件 608 座，中心距约 91.00 mm',4,'另两只 6900 的座已在 M3 龙门，轴承另计。','件','试印')
change('F08','M2 后跨桥与尾盖','含飞轮电机摇篮和编码器舱',2,'另列 M3、M4，不采购原固定板与两根侧梁。','件','试印')
change('C02','M6 环框','含两处 M7 防转螺母座',1,'先印前框试片，该试片不计成车件。','件','试印')
change('C04','上舱检修底板','180 × 154，带过线窗与支承筋',1,'实测端子朝向和散热后再定固定孔。','件','试印')
change('C10','齐平顶壳与舱门','一体式顶壳及前门各 1',2,'上舱布置电控，保留外部顶面。','件','试印')
change('E02','M7 加宽电池抽屉','80 × 40 × 40 本体量规',1,'原后舱设备托已取消。','件','试印')
change('E05','电池固定','20 × 1 mm 绑带加 2 mm 护垫',1,'按一套含各一件，避免多层接头卡轨。','套')
change('M01','四向对接电磁铁','朗硕达 LSD-P34/18 DC 24 V',4,'交易成功 2 只，另一单已关闭。先验单对，再补同款。','只','核样后补')
change('M06','磁头安装螺钉','M4×10 暂定 3，M4×8 暂定 1',4,'核螺孔有效深度。连接座 16 组另列。')
change('M07','一体式对接支臂','左右前各一，后叉耳和摆臂各一',5,'一体 V 槽及棱台，无独立套环及其 M3 锁紧件。','件','试印')
change('P01','6S 电池','Tattu 3.0 1300 mAh 120C XT60',1,'一次装一块，另一块轮换，禁按并联计算。','块','保留验收')
change('P02','主入口保护','防误插、浪涌控制、直流保险及座',1,'结合故障电流、线径和分断能力核定。','套','待电气复核')
change('P03','总断电手段','满足 6S 实际峰值及直流分断条件',1,'须独立于主机操作。','套','待电气复核')
change('P04','分电与支路保护','四支路，MAG4 支路保险另列',1,'按接头、回流和额定电流定。不以粗线端子夹细尾线。','套','待电气复核')
change('P05','装车 Pi 供电','USB-C PD 5 V 5 A，输入需覆盖 25.2 V 和实测峰值',1,'先复核已购板完整型号与输入范围。若不符，补合规电源。','块','待电气复核')
change('P07','车端接插与线束','电池和电机匹配插头，MAG4 另计',1,'不采购原 2×3 GPIO 跳线。','套','核线束')
change('K02','启动卡','适配树莓派系统的存储卡',1,'散热器转入 MAG4 表。','张','核库存')
change('K04','USB 数据线','USB-CAN、MKS、IMU 各一路',3,'中排 USB 接集线器。先核套装自带线及弯头。','条','核线束')
change('F_E02','飞轮驱动','MKS ODRIVE MINI',1,'上舱试放，核 J4、固件版本和制动支路。','块','保留验收')
change('F_E04','外置磁编码器','AS5047P SPI 候选，PCB 目标 ≤20 × 20',1,'小磁铁不含编码器。先核主板固件、J4 和传感器供电。','块','待电气复核')
change('T04','制动及再生能量处理','按驱动板版本、母线峰值和能量选型',None,'原电控表 2 Ω 50 W 不直接沿用。','套','待电气复核')
drop={'W02':'已购蜂窝轮','W03':'蜂窝轮无内胎','W10':'6001 座已并入 M1','W11':'仅 B 路线需要替换法兰','C12':'顶面并入 C10','E01':'环框并入 C02','E03':'改 MAG4 L16 支柱','M02':'已购 24 V P34/18','M03':'改用 MAG4','M04':'MAG4 板载续流','M08':'支臂已一体化','F_E03':'ODESC 订单关闭','M01*':'与机械 M01 同一项','M03*':'外置板取消','M04*':'续流件已上板','M_E04':'MAG4 直插'}
additions=[
 ('F11','飞轮轴向定位隔套','Ø8 孔，外径 14，长 8 mm',2,'件','两根从动轴各一。','待核尺寸'),
 ('F_MAG','编码小磁铁','疑 D6 × d2.5 × 1.2 径向环磁',1,'包','一包验样，磁场及充磁方向合格后才能用。','保留验收'),
 ('C13','M3 主动轴龙门','一体化前跨桥',1,'件','含共用轴轴承安装结构。','试印'),
 ('C14','M4 支承','飞轮前后左右托架',4,'件','与 M1 配合。','试印'),
 ('C15','跨桥紧固件','M4×16 及配套件',8,'套','穿过左右叉臂，核沉头与锁紧。','待核尺寸'),
 ('M09','磁头座紧固','M4×12 与配套螺纹连接',16,'套','四面各 4，核嵌件长度和孔径。','待核尺寸'),
 ('E07','抽屉锁固','M3×16，Ø7 薄垫，AF5.5 防松螺母',2,'套','两处螺母均要防脱，核长度。','待核尺寸'),
 ('E08','上舱试放固定','非导电绑带或夹具',1,'套','支承筋仅固定量规，不向元件施压。','待核尺寸'),
 ('P05T','已购 PD 板','疑 9–24 V 转 5 V 5 A',1,'块','保留台架。未核电源上限前不得接满电 6S。','仅台架'),
 ('K05','USB 集线器候选','多路数据，E5 预算 52 × 16 × 16',1,'件','实测能否从中排 USB 引出，核电流与回灌。','核线束'),
 ('K06','Pi 供电弯头','5 A 数据协商，外露包络试算 16 × 10 × 14',1,'条','先核现有电源配线，插头中心和弯折半径待测。','核线束'),
 ('F12','编码器线束','MKS J4 至外置 SPI 板',1,'套','核配套插壳、固件与针序。','核线束')]
def read(p):
    with p.open(encoding='utf-8-sig',newline='') as f:return list(csv.reader(f))[1:]
def build():
    out=[];omitted=[]
    for f in ('mechanical','electrical'):
        for line,r in enumerate(read(B/(f+'-bom-r1b.csv')),2):
            key,_,name,spec,num,unit=r[:6]
            src=('机械' if f=='mechanical' else '电控')+f' L{line}'
            if key in drop:
                omitted.append([key,name,drop[key],src]);continue
            default=(name,spec,int(num) if num else None,unit,'先盘点库存，数量按单机净用量。','核库存')
            if key in ['T01','T03']:default=(name,spec,None,unit,'台架共享，先查实验室。','共用设备')
            if key=='F_E01':default=(name,spec,1,unit,'截图未见。核电机底座、输出面、轴端与 MKS 参数。','确认型号')
            if key in ['S04','F09','C03','E04','E06','C06','C07','C08','S05','S01','S02','S03','S06','C09']:
                default=(name,spec,default[2],unit,'核对供货附件和各连接点。数值为原备料参考，防止重复。','紧固待核')
            if key=='C11':default=(name,spec,None,unit,'选用外部载荷时另配。','选配')
            if key=='C01':default=(name,spec,2,unit,'左右各一，已含轮轴承座。','试印')
            out.append([key,*override.get(key,default),src])
    out.extend([*r,'改版设计'] for r in additions)
    for i,r in enumerate(read(D.parent.parents[1] / 'hardware'/'electronics/mag4/BOM.csv'),2):
        if r[0] in ('沿用','独立台架'):continue
        code=f'A{i:02}'
        out.append([code,r[1]+' '+r[2],r[6]+' '+r[7]+(' '+r[9] if r[9] else ''),int(r[3]),r[4],r[8],'MAG4 备料',f'MAG4 L{i}'])
    idx={r[0]:r for r in out}
    assert len(idx)==len(out) and set(override)<=set(idx)
    assert all(z[5] in idx and idx[z[5]][4]==z[3] for z in orders if z[4]!='交易关闭')
    for row in out:
        key,name,spec,need,u,note,state,src=row
        linked=[z for z in orders if z[5]==key and z[4]!='交易关闭']
        bought=sum(z[2] for z in linked)
        row.extend([bought if linked else None,max(need-bought,0) if need is not None else None])
    # Ordered first, followed by high-priority evidence gaps.
    priority='M01 B03 P05 P05T F_E02 F_E01 F_E04 F_MAG W01 P01 D_E01 F04 B01 B02 B04 B05 B08 K01 K03 D_E02'.split()
    out.sort(key=lambda r:priority.index(r[0]) if r[0] in priority else 999)
    return dict(orders=orders,items=out,omitted=omitted)
if __name__=='__main__':
    data=build()
    print(len(data['items']),len(data['orders']),len(data['omitted']))
    (D/'stock.json').write_text(json.dumps(data,ensure_ascii=False,indent=1),encoding='utf8')
    with (D/'single_unit.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['编号','零件','候选规格','基数','单位','核对要点','处理','来源行','截图有效订单量','未覆盖量（仅截图，不等于应下单）'])
        w.writerows(data['items'])
    template=(D/'inventory.in.html').read_text(encoding='utf8')
    (D/'inventory.html').write_text(template.replace('/*STOCK*/',json.dumps(data,ensure_ascii=False)),encoding='utf8')
