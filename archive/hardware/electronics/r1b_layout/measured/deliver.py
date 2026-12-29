"""Export grouped STEP, trial solids and viewer for the measured battery."""
import json
import sys
from ..inboard import deliver as parent
from archive.hardware.r1b_fit.battery.verify import printable
from . import build as fit
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.dock_wiring.geometry import report

HERE,b,c,m=fit.HERE,fit.b,fit.c,fit.m
STEP=HERE/'R1B-measured.step'
CACHE=m.ROOT/'tmp/electronics_fit/measured_mesh.json'
TITLES=dict(parent.TITLES,pack='09 · 实测电池与薄托盘',exit='18 · 电池线根假设 勿加工')


def records(data,parts):
    for g,n,s,col in parent.records(*data):
        if n=='MF-023':
            n,col='M7 / thin slide trial','518796'
        if n=='MF-040':
            n,col='38 x 77.4 x 38.5 mm','B4C8D3'
        yield g,n,s,col
    for n,s in parts.items():
        if n in ('Body','Tray'):
            continue
        if n in fit.ROOTS:
            yield 'exit',n,s,{'Main A':'D05232','Main B':'303A4A'}.get(n,'8E5EBE')
        else:
            yield 'pack',n,s,'9CA7AF' if n=='Pad' else '13576B'


def assemble(result):
    data,parts=result
    rows=list(records(data,parts))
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
    b.write_step(HERE/'M7-measured.step','M7 / thin slide trial',parts['Tray'])
    print_checks={'carrier':printable(HERE/'M7-trial.stl',parts['Tray']),
                  'dummy':printable(HERE/'Battery-gauge.stl',fit.gauge())}
    report(HERE/'roundtrip.json',dict(**result,sha256=m.digest(STEP),mesh=print_checks))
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