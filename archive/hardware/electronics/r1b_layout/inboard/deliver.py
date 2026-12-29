"""Generate the checked, grouped STEP and standalone viewer, without changing V1."""
import json
import sys
from .. import deliver as v1
from . import build as fit
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.geometry import report

HERE,b,c,m=fit.HERE,fit.b,fit.c,fit.m
STEP=HERE/'R1B-inboard.step'
CACHE=m.ROOT/'tmp/electronics_fit/inboard_mesh.json'
TITLES=dict(v1.TITLES,tray='05 · MF-047 两窗与出线罩试样',frame='10 · 车架与局部开孔试样',
            arm='11 · 左右磁座支臂',drive='12 · 飞轮与传动参考',lead='13 · 电池与 USB 线径量规',
            dd='14 · DD9015 电源路径',mks='15 · MKS 电源路径',mag='16 · MAG4 J6 电源路径',
            buck='17 · Pi 降压输入路径')


def records(fixed,pi,rev,labels,wires,dev,mounts,leads):
    old={k:m.block(m.GAUGES[k]) for k in ('PD 24V variant','CANable allowance')}
    for g,name,s,rgb in v1.parts(fixed,pi,rev,labels,wires,old,{}):
        if g in ('pd','can'):
            s=(fit.pd_pose if g=='pd' else fit.p.port)(s)
            limit=c.bb(dev['PD 24V variant' if g=='pd' else 'CANable allowance'])
            for j,x in enumerate(c.bb(s)):
                if (x-limit[j])*(1 if j<3 else -1)<-1e-5:
                    raise ValueError(name)
        if name=='MF-022':name='MF-022 / two slot trial'
        yield g,name,s,rgb
    for k,s in dev.items():
        if k in ('PD 24V variant','CANable allowance'):
            continue
        if k=='mjpower-ss r2':yield 'pdb',k,s,'E29C32'
        elif k=='IMU reserve':yield 'imu',k,s,'935CC1'
        else:yield 'gauge',k,s,'35BAC8' if k=='Fan keepout' else 'F18C60'
    for k,s in leads.items():
        group,color={'DD9015':('dd','E76427'),'MKS':('mks','B74885'),
            'J6':('mag','7956C5'),'Buck':('buck','078875'),'Pi':('lead','079981'),
            'Battery':('lead','C72F39'),'CANable':('lead','1766A6')}[k.split()[0]]
        yield group,k,s,color
    which={'MF-047':'tray','Cable':'tray','PDB':'pdb','PD':'pd','CAN':'can','IMU':'imu'}
    for k,s in mounts.items():
        yield which[k.split()[0]],k,s,'BACBD7' if k.startswith('MF') else '648399'
    for n,s in fixed.items():
        k=n.split(':')[0]
        if n=='LB1:143.0': yield 'frame','LB1 alternate profile',s,'8290A6'
        if k in ('MF-054A',):yield 'arm',n,s,'617789'
        if k in ('MF-028','D37','M2E'):
            yield 'drive',n,s,'7190A3' if k=='MF-028' else '546C80'
    yield 'space','164 x 116 x 66 mm',m.block(fit.SPACE),'32BC96'


def assemble(data):
    rows=list(records(*data))
    groups={title:[] for title in TITLES.values()}
    for key,name,s,rgb in rows:
        if key=='space':
            continue
        export.COL[rgb]=rgb
        if not s.Location().IsIdentity():
            s=b.BRepBuilderAPI_Transform(s.Located(b.TopLoc_Location()),
                                        s.Location().Transformation(),True).Shape()
        groups[TITLES[key]].append((name,s,rgb))
    result=export.write(STEP,groups)
    print('STEP',result,flush=True)
    b.write_step(HERE/'MF-047-inboard.step','MF-047 / two window study',data[6]['MF-047 windows'])
    b.write_step(HERE/'MF-022-trial.step','MF-022 / two slot trial',fit.p.one(data[0],'MF-022'))
    report(HERE/'roundtrip.json',dict(**result,sha256=m.digest(STEP)))
    model=[dict(g=k,n=n,c='#'+color,**b.mesh(shape)) for k,n,shape,color in rows]
    # Keep the motor supplier mesh for locating the tentative exit in the viewer.
    for key,shape in data[0].items():
        if key.startswith('D23:'):
            model.append(dict(g='drive',n=key,c='#718296',**b.mesh(shape)))
    CACHE.write_text(json.dumps(model,ensure_ascii=False,separators=(',',':')),encoding='utf8')


def viewer():
    lib=m.ROOT/'hardware/scripts/viewer_lib'
    template=(HERE/'view.in.html').read_text('utf8')
    js=(lib/'three.min.js').read_text('utf8')
    license_text=(lib/'three-LICENSE.txt').read_text('utf8')
    assert template.count('/*MODEL*/')==1 and template.count('<!--LIB-->')==1
    page=template.replace('<!--LIB-->','<script>/*'+license_text+'*/\n'+js+'\n</script>')
    (HERE/'index.html').write_text(page.replace('/*MODEL*/',CACHE.read_text('utf8')),encoding='utf8')


if __name__=='__main__':
    if '--viewer-only' not in sys.argv:
        assemble(fit.main())
    if (HERE/'view.in.html').exists():
        viewer()