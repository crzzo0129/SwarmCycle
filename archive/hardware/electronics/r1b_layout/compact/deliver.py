"""Generate the checked, grouped STEP and standalone viewer, without changing V1."""
import json
import sys
from .. import deliver as v1
from . import build as fit
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.geometry import report

HERE, b, c, m = fit.HERE, fit.b, fit.c, fit.m
TITLES = dict(v1.TITLES, tray='05 · MF-047 三窗试样', wall='11 · 上壳局部安装面',
              space='12 · 上舱预留空间 仅供检查')


def records(fixed,pi,rev,labels,wires,gauges,mounts):
    # Reuse only unmodified subassemblies from the earlier layout.
    old = {k:m.block(m.GAUGES[k]) for k in ('PD 24V variant','CANable allowance')}
    for g,name,s,rgb in v1.parts(fixed,pi,rev,labels,wires,old,{}):
        if g in ('pd','can'):
            s = (fit.back if g=='pd' else fit.port)(s)
            limit = c.bb(gauges['PD 24V variant' if g=='pd' else 'CANable allowance'])
            for j,x in enumerate(c.bb(s)):
                if (x-limit[j])*(1 if j<3 else -1)<-1e-5:
                    raise ValueError(name)
        yield g,name,s,rgb
    for k,s in gauges.items():
        if k in ('PD 24V variant','CANable allowance'):
            continue
        if k=='mjpower-ss r2':
            yield 'pdb',k,s,'E29C32'
        elif k=='IMU reserve':
            yield 'imu',k,s,'935CC7'
        else:
            yield 'gauge',k,s,{'USB data':'1974CD','Pi power':'1D9286','Battery elbow':'D55B3D',
                'Fan keepout':'35BAC8'}.get(k,'F18C60')
    which = {'MF-047':'tray','PDB':'pdb','PD':'pd','CAN':'can','IMU':'imu'}
    for k,s in mounts.items():
        yield which[k.split()[0]],k,s,'B9CAD3' if k.startswith('MF') else '708C9C'
    # Extract the real bearing surfaces from the *unmodified* shell. The lid
    # and the other walls are deliberately omitted so the parts remain visible.
    for name,box in [('MF-048 left section',(-66,-79,313,70,-73,391)),
                     ('MF-048 rear section',(-91,-59,313,-86,59,391))]:
        op=b.BRepAlgoAPI_Common(fit.one(fixed,'MF-048'),m.block(box))
        assert op.IsDone()
        yield 'wall',name,op.Shape(),'9BB0BC'
    yield 'frame','D37',fit.one(fixed,'D37'),'617686'
    # Viewer-only volume is not a manufacturable part.
    yield 'space','120 x 74 x 62 mm',m.block(fit.SPACE),'32BC96'


def assemble():
    data=fit.main()
    rows=list(records(*data))
    groups={title:[] for key,title in TITLES.items() if key!='space'}
    for key,name,s,rgb in rows:
        if key=='space':
            continue
        export.COL[rgb]=rgb
        if not s.Location().IsIdentity():
            s=b.BRepBuilderAPI_Transform(s.Located(b.TopLoc_Location()),
                                        s.Location().Transformation(),True).Shape()
        groups[TITLES[key]].append((name,s,rgb))
    result=export.write(fit.STEP,groups)
    print('STEP',result,flush=True)
    b.write_step(HERE/'MF-047-compact.step','MF-047 / three window study',data[-1]['MF-047 three windows'])
    report(HERE/'roundtrip.json',dict(**result,sha256=m.digest(fit.STEP)))
    model=[dict(g=k,n=n,c='#'+color,**b.mesh(shape)) for k,n,shape,color in rows]
    fit.CACHE.write_text(json.dumps(model,ensure_ascii=False,separators=(',',':')),encoding='utf8')


def viewer():
    lib=m.ROOT/'hardware/scripts/viewer_lib'
    template=(HERE/'view.in.html').read_text('utf8')
    js=(lib/'three.min.js').read_text('utf8')
    license_text=(lib/'three-LICENSE.txt').read_text('utf8')
    assert template.count('/*MODEL*/')==1 and template.count('<!--LIB-->')==1
    page=template.replace('<!--LIB-->','<script>/*'+license_text+'*/\n'+js+'\n</script>')
    (HERE/'index.html').write_text(page.replace('/*MODEL*/',fit.CACHE.read_text('utf8')),encoding='utf8')


if __name__=='__main__':
    if '--viewer-only' not in sys.argv:
        assemble()
    if (HERE/'view.in.html').exists():
        viewer()

