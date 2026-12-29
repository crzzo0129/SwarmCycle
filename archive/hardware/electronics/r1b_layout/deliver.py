"""Colour STEP plus the offline review model. Run after layout.py."""
import json
import sys

from . import layout as m
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.geometry import report

b,c = m.b,m.c
HERE = m.HERE
CACHE = m.ROOT/'tmp/electronics_fit/assembly.json'
STEP = HERE/'R1B-electronics.step'
TITLES = {'pdb':'01 · mjpower-ss r2', 'pd':'02 · Pi PD 外形示意', 'can':'03 · CANable 尺寸预留',
    'imu':'04 · IMU 预留','tray':'05 · 检修底板与绝缘支承试样', 'pi':'06 · Pi 5 与 MAG4 Rev B',
    'wire':'07 · 四路磁铁走线', 'gauge':'08 · 插头及线束空间 请勿加工',
    'pack':'09 · 电池与原抽屉参考','frame':'10 · 车架局部参考'}


def illustration():
    # Visual detail within verified rectangular limits only. Fan, connector
    # and screen-print positions are illustrative, not fabrication datums.
    yield 'pd','PD / base',c.box(-83,-38,317,44,59,4),'294054'
    yield 'pd','PD / PCB',c.box(-83,-38,321,44,59,1.6),'246EA5'
    yield 'pd','PD / DC input',c.box(-57,-38,322.6,11,11,9),'284056'
    yield 'pd','PD / C input',c.box(-74,-38,322.6,9,8,3.5),'B9CFD8'
    yield 'pd','PD / C output',c.box(-55,14,322.6,9,7,3.5),'BED2DD'
    yield 'pd','PD / A output',c.box(-76,9,322.6,14,12,7),'B3C8D8'
    yield 'pd','PD / cooler frame',c.cut(c.box(-77,-25,328,32,32,11),
        c.cyl((-61,-9,327),b.Z,15,13)),'283746'
    yield 'pd','PD / fan',c.cyl((-61,-9,328),b.Z,7.3,11),'455A69'
    for i in range(7):
        yield 'pd',f'PD / blade {i}',c.move(c.box(-53.7,-10.8,330,7,3.6,7),
            yaw=360*i/7,pivot=(-61,-9,330)),'596B7C'
    yield 'can','CANable / board allowance',c.box(-24,44,317,62,20,1.6),'16649F'
    yield 'can','CANable / plug allowance',c.box(-30,45,318.6,20,18,13.4),'218D73'
    yield 'can','CANable / USB allowance',c.box(31,49,318.6,9,10,4),'C3D3DD'
    yield 'can','CANable / electronics',c.box(6,49,318.6,10,10,2),'253A4B'
    for i in range(3):
        yield 'can',f'CANable / terminal {i}',c.cyl((-26,48+i*6,332),b.Z,1.65,1),'CDDADD'


def parts(fixed,pi,rev,labels,wires,gauges,shelf):
    for group,n,s,color in illustration():
        gauge = gauges['PD 24V variant' if group=='pd' else 'CANable allowance']
        bounds = c.bb(gauge)
        for j,v in enumerate(c.bb(s)):
            if (v-bounds[j])*(1 if j<3 else -1)<-1e-5:
                raise ValueError('Outside checked bounds: '+n)
        yield group,n,s,color
    for k,s in gauges.items():
        if k in ('PD 24V variant','CANable allowance'):
            continue
        if k=='mjpower-ss r2':
            yield 'pdb',k,s,'D79025'
        elif k=='IMU reserve':
            yield 'imu',k,s,'955CC1'
        else:
            yield 'gauge',k,s,'EF8865'
    for k,s in shelf.items():
        yield 'tray',k,s,'BDCBD1' if k.startswith('MF') else '899FA8'
    for k,s in pi.items():
        yield 'pi',k,s,{'Pi 5 PCB':'26996A','GPIO':'21364A'}.get(k,'96B8C1')
    for k,s in rev.items():
        i=int(k[1:])
        color = ('068779' if i==0 else 'D9A433' if i in (100,115) else '268860'
                 if i in (96,97,98,99,105,108,111,114) else '213F4B' if i<40 else '91A7B5')
        yield 'pi',k+' / '+labels[k],s,color
    for k,s in wires.items():
        yield 'wire',k,s,'E75538' if '.1.' in k else '344C82'
    for key,s in fixed.items():
        k = key.split(':')[0]
        if k in ('R01','R02','MF-022','MF-043','L02'):
            yield 'frame',k,s,'879CAD'
        if k in ('MF-040','MF-023'):
            yield 'pack',k,s,'696796' if k=='MF-040' else 'A0AEBC'


def assemble():
    fixed,old,power,hashes = m.load_context()
    checks = json.loads((HERE/'checks.json').read_text('utf8'))
    assert checks['inputs']==hashes and not any(checks['affected_pairs_mm3'].values())
    assert checks['limits_mm']==json.loads(json.dumps(m.GAUGES))
    assert checks['windows_xywh']==json.loads(json.dumps(m.WINDOWS))
    assert checks['supports_xy']==json.loads(json.dumps(m.SUPPORTS))
    gauges = {'mjpower-ss r2':power}|{k:m.block(v) for k,v in m.GAUGES.items()}
    pi,rev,labels,wires,_ = m.lower()
    shelf = m.deck(old['MF-047'])
    records = list(parts(fixed,pi,rev,labels,wires,gauges,shelf))
    groups = {t:[] for t in TITLES.values()}
    for key,n,s,color in records:
        export.COL[color] = color
        # Flatten imported STEP locations so XCAF leaf definitions and displayed
        # instances are both expressed in the vehicle coordinate system.
        if not s.Location().IsIdentity():
            transform = s.Location().Transformation()
            s = b.BRepBuilderAPI_Transform(s.Located(b.TopLoc_Location()),transform,True).Shape()
        groups[TITLES[key]].append((n,s,color))
    result = export.write(STEP,groups)
    print(result,flush=True)
    b.write_step(HERE/'MF-047-trial.step','MF-047 / five window study',shelf['MF-047 trial'])
    report(HERE/'roundtrip.json',dict(**result,sha256=m.digest(STEP)))
    model = [dict(g=k,n=n,c='#'+color,**b.mesh(s)) for k,n,s,color in records]
    CACHE.write_text(json.dumps(model,ensure_ascii=False,separators=(',',':')),encoding='utf8')
    print('Meshed',len(model),flush=True)


def viewer():
    template = (HERE/'view.in.html').read_text('utf8')
    lib = m.ROOT/'hardware/scripts/viewer_lib'
    js = (lib/'three.min.js').read_text('utf8')
    license_text = (lib/'three-LICENSE.txt').read_text('utf8')
    assert template.count('/*MODEL*/')==1 and template.count('<!--LIB-->')==1
    text = template.replace('<!--LIB-->','<script>/*'+license_text+'*/\n'+js+'\n</script>')
    (HERE/'index.html').write_text(text.replace('/*MODEL*/',CACHE.read_text('utf8')),encoding='utf8')


if __name__=='__main__':
    if '--viewer-only' not in sys.argv:
        assemble()
    if (HERE/'view.in.html').exists():
        viewer()

