"""Build the secured R1B trial without mutating either reference or SolidWorks."""
from pathlib import Path
from tempfile import TemporaryDirectory
from time import sleep
import json
from zipfile import ZIP_DEFLATED, ZipFile

from .. import layout as m
from ..ring15.check import valid
from archive.hardware.r1b_fit.dock_wiring import export
from archive.hardware.r1b_fit.battery.verify import printable
from . import accessory, drive, frame, guard, peripheral

c,b=m.c,m.b
HERE=Path(__file__).resolve().parent
BASE=HERE.parent/'ring15'
SOURCE=BASE/'R1B-ring-15.step'
STEP=HERE/'R1B-secured.step'
CACHE=m.ROOT/'tmp/electronics_fit/secured_mesh.json'
DETAIL=HERE/'parts'
CUSTOM={
    'MF-022-secured':frame.RING, 'L02-secured':'L02','R02-secured':'R02',
    'M7-slide':'M7 / thin slide trial','M7-gate':guard.GATE,
    'M7-strip-L':'Battery tapped strip -57','M7-strip-R':'Battery tapped strip +57',
    'PDB-carrier':'PDB tapped carrier','PDB-film':'PDB dielectric 0.2',
    'PD-lower':'PD lower cradle','PD-upper':'PD upper keeper',
    'CAN-upper':'CAN cradle top','CAN-lower':'CAN cradle bottom',
    'IMU-pocket':'IMU pocket','IMU-pad':'IMU isolating pad',
    'M2B-secured':'M2B','M2D-adapter':'Drive M2D keyed adapter','MF-034-shim':'Drive MF034 face shim',
    'Aux-shelf':'Aux tie shelf','MF-047':'MF-047'
}


def read(path):
    return json.loads(path.read_text('utf8'))


def save(path,data):
    path.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf8')


def environment(items,raw):
    # Superseded parts, the two former shells, former lid hardware and old LB1.
    skip={'MF-048','MF-049','MF-022','MF-043','MF-040','MF-023','R01','R02','L02'}
    short={'M2A','M2B','M2C','M2D','MF-034'}
    out=dict(items)
    for k,s in raw.items():
        part=k.split(':')[0]
        if part in skip or k in items or k=='LB1:143.0':continue
        if part in ('E12','E14') and c.bb(s)[5]>308:continue
        name=part if part in short else k
        assert name not in out,name
        out[name]=s
    return out


def assemble(items,raw,hashes):
    assert hashes==read(BASE/'fit.json')['inputs']
    assert m.digest(SOURCE)==read(BASE/'roundtrip.json')['sha256']
    full=environment(items,raw)
    new,cuts={},{}
    for mod in (frame,guard,peripheral,drive,accessory):
        add,remove=mod.design(full)
        assert not (add.keys()&(new.keys()|full.keys()))
        new.update(add)
        for k,tools in remove.items():
            assert k in full,k
            if tools is None:
                assert k not in cuts
                cuts[k]=None
            else:
                cuts.setdefault(k,[]).extend(tools)
    hosts={k:c.cut(full[k],*tools) for k,tools in cuts.items() if tools is not None}
    hosts.update(guard.add_rear_stops(hosts))
    hosts['R02']=frame.index_pi(hosts['R02'])
    new[guard.GATE]=accessory.lead_slots(new[guard.GATE])
    kept={k:s for k,s in full.items() if k not in cuts}
    return kept|hosts|new,hosts,new


def metadata(items,final,new):
    # Preserve the reviewed assembly colours and group names, not its mesh.
    html=(BASE/'index.html').read_text('utf8')
    ref=json.JSONDecoder().raw_decode(html.split('const data=',1)[1])[0]
    rows={r['n']:(r['g'],r['c'][1:]) for r in ref if r['n'] in items and r['n'] in final}
    assert rows.keys()==items.keys()&final.keys()
    for k in final:
        if k in rows:continue
        if k in ('M2A','M2B','M2C','MF-034') or k.startswith(('M2F:','D23:')) or k in {
                'M3-10:148.0','M3-10:153.0','M3-10:155.0','M3-10:160.0'}:
            rows[k]=('drive','718296')
        elif k.startswith(('M4-FL:','MF-055A:','MF-056B:','MF-054B:')):
            rows[k]=('arm','688597')
    for k in new:
        if k==guard.GATE:group,color='gate','159C8D'
        elif guard.removable(k):group,color='bolts','FCC06A'
        else:
            group,color={
                'Battery':('keeper','B56721'),'Fork':('forkfix','1C8C9C'),
                'Dock':('dockfix','9E671D'),'Roller':('forkfix','AC6A28'),
                'Drive':('motorfix','CD6739'),'PDB':('pfix','B47423'),
                'Aux':('aux','6577AA'),'CAN':('cfix','368BA5'),
                'IMU':('ifix','9275BC'),'PD':('dfix','CD663D')
            }[k.split()[0]]
            if k.endswith('reference'):group,color='drive','54705B'
            if 'liner' in k or 'insulat' in k or 'dielectric' in k:color='E6DDC7'
            if any(w in k for w in (' M2',' M3','gauge')) and 'M2D' not in k:color='B29259'
        rows[k]=(group,color)
    return rows


def assembly_step(final,rows):
    groups={}
    for k,(group,color) in rows.items():
        if k.startswith('D23:'):continue  # DD9015 remains a viewer-only reference, as in ring15.
        s=final[k]
        export.COL[color]=color
        if not s.Location().IsIdentity():
            s=b.BRepBuilderAPI_Transform(s.Located(b.TopLoc_Location()),
                                        s.Location().Transformation(),True).Shape()
        groups.setdefault(group,[]).append((k,s,color))
    checks=export.write(STEP,groups,purpose="电子舱固定与换电试装")
    save(HERE/'roundtrip.json',dict(**checks,sha256=m.digest(STEP)))
    print('Reimported STEP',checks,flush=True)


def battery_detail(recovered,rows):
    """Lightweight subset for inspecting gate, drawer and both positive stops."""
    groups={}
    for k,(group,color) in rows.items():
        if group in ('gate','bolts','keeper','pack','exit','rim') or k in ('L02','R02'):
            s=recovered[k]
            export.COL[color]=color
            if not s.Location().IsIdentity():
                s=b.BRepBuilderAPI_Transform(s.Located(b.TopLoc_Location()),
                                            s.Location().Transformation(),True).Shape()
            groups.setdefault(group,[]).append((k,s,color))
    path=HERE/'M7-retention.step'
    checks=export.write(path,groups,purpose="电池托盘及前后止挡试装")
    save(HERE/'battery-step.json',dict(**checks,sha256=m.digest(path)))
    print('Battery STEP',checks,flush=True)


def mesh(final,rows):
    CACHE.parent.mkdir(parents=True,exist_ok=True)
    data=[dict(g=group,n=k,c='#'+color,**b.mesh(final[k])) for k,(group,color) in rows.items()]
    CACHE.write_text(json.dumps(data,ensure_ascii=False,separators=(',',':')),encoding='utf8')


def individual(final):
    DETAIL.mkdir(exist_ok=True)
    # Validate a fresh file before replacing any earlier export. On Windows the
    # indexer may briefly hold a previous STEP open when exports run back-to-back.
    with TemporaryDirectory(dir=DETAIL) as folder:
        staged=Path(folder)
        result=_export_parts(final,staged)
        for src in staged.iterdir():
            for attempt in range(7):
                try:
                    src.replace(DETAIL/src.name)
                    break
                except PermissionError:
                    if attempt==6:raise
                    sleep(.1*(1+attempt))
    save(HERE/'parts.json',result)
    print('Individual parts',len(result),flush=True)


def _export_parts(final,staged):
    result={}
    for title,key in CUSTOM.items():
        g=final[key]
        path=staged/(title+'.step')
        assert valid(g),key
        b.write_step(path,title,g)
        check=b.read_step(path)
        delta=c.vol(check)-c.vol(g)
        assert valid(check) and abs(delta)<.01,key
        result[title]=dict(assembly_name=key,volume_change_mm3=delta,sha256=m.digest(path))
    for key in ('M7-slide','M7-gate','Aux-shelf'):
        s=final[CUSTOM[key]]
        if key=='M7-gate':
            # Put the flush outer face on the bed with the raised lands on top.
            import math
            rot=b.gp_Trsf()
            rot.SetRotation(b.gp_Ax1(b.gp_Pnt(),b.gp_Dir(0,1,0)),math.pi/2)
            s=b.BRepBuilderAPI_Transform(s,rot,True).Shape()
        result[key]['mesh']=printable(staged/(key+'.stl'),s)
    return result



def verify(items,raw,hashes,final,hosts,new):
    assert all(valid(g) for g in (new|hosts).values())
    # Test the installed configuration, including the surrounding snapshot instances.
    tests={'new_pairs':m.clashes(new),
           'new_vs_surroundings':m.clashes(new,{k:g for k,g in final.items() if k not in new})}
    additions={k:c.cut(hosts[k],items[k]) for k in ('L02','R02')}
    tests['fork_additions']=m.clashes(additions,{k:g for k,g in final.items() if k not in additions})
    positions={'slot_to_round':[(x,z) for x in (-31.5,19) for z in (260.35,281.35)],
               'PDB_board_XZ':frame.AXES,'PDB_ring_XZ':frame.TABS,
               'fork_XY':frame.FORK,'MKS_board_YZ':drive.BOARD_HOLES}
    # Engage all four board-to-carrier fasteners, all four lugs and each pressed sleeve.
    contacts={}
    def touch(k,n):
        dist=c.distance(final[k],final[n])
        assert dist<1e-4,(k,n,dist)
        contacts[k+' / '+n]=round(dist,6)
    for i in range(1,5):
        for k in ('PDB board M2x4 ','PDB carrier M2x5 CSK '):
            touch(k+str(i),'PDB tapped carrier')
        touch(f'Fork M3x12 {i}',f'Fork M3 threaded bush {i}')
        touch(f'Fork M3 threaded bush {i}','L02' if frame.FORK[i-1][1]<0 else 'R02')
    bolts=[k for k in final if k.startswith('M4-FL:')]
    assert len(bolts)==16
    for i in range(1,17):
        k=f'Dock M4 threaded bush {i:02}'
        touch(k,frame.RING)
        other,=[n for n in bolts if c.broad(c.bb(final[k]),c.bb(final[n]))
                and c.distance(final[k],final[n])<1e-4]
        touch(k,other)
        bolts.remove(other)
    for x in (-52.5,52.5):
        touch(f'Aux M3x8 {x}',f'Aux M3 threaded bush {x}')
        touch(f'Aux M3 threaded bush {x}',frame.RING)
    for y in guard.SIDES:
        for z in guard.LEVELS:
            touch(f'Battery gate M3x8 {y:+d} {z}',f'Battery tapped strip {y:+d}')
        touch(f'Battery keeper M3x5 {y:+d}',f'Battery tapped strip {y:+d}')
    for k in new:
        if k.startswith('CAN M2.5'):touch(k,'CAN cradle '+k.split()[2])
        if k.startswith('PD M2x5'):touch(k,'PD upper keeper' if 'upper' in k else 'PD lower cradle')
        if k.startswith('IMU M2.5'):touch(k,'IMU pocket')
        if k.startswith('Drive PCB') and 'M3x5' in k:touch(k,'Drive M2D keyed adapter')
    for x,z in positions['slot_to_round']:
        gauge=c.cyl((x,49,z),b.Y,1.2,6)
        assert c.common(gauge,final['R02'])<m.EPS
        wall=b.ring((x,49,z),b.Y,1.55,1.2,6)
        assert abs(c.common(wall,final['R02'])-c.vol(wall))<m.EPS
    # Verify the two gaps around the rear cradle and the cage, including the new relief.
    touch('M2B','Drive M2D keyed adapter')
    touch('M2B','M2A')
    assert c.distance(final['M2B'],final['Drive MKS AUX reference'])>.8
    tests['shelf_space']=m.clashes({'90x30x11 space':c.box(-45,-55,310,90,30,11)},final)
    tests['lid_before_PDB']=m.clashes(
        {str((x,y)):c.cyl((x,y,264),b.Z,3.5,36) for x in (-82,82) for y in (-70,70)},
        {k:g for k,g in final.items() if not k.startswith(('M4x32 bolt','mjpower-ss','PDB '))})
    assert not any(tests.values()),tests
    check=guard.verify_guard(final)
    assert abs(check['tray_stop_gap_mm']-.4)<1e-5
    def gap(key,other):
        return round(c.distance(final[key],final[other]),5)
    gaps={'AUX_to_cage':gap('Drive MKS AUX reference','M2B'),
          'LB1_to_board':gap('Roller LB1 M4x16 low head','mjpower-ss r2'),
          'PD_to_motor':gap('PD lower cradle','M2C'),
          'PD_screw_to_rear':gap('PD M2x5 upper -9','MF-056B:0.0'),
          'MKS_feed_to_socket':gap('MKS feed','Drive MKS power 2P reference'),
          'PDB_head_to_B':min(gap(f'PDB board M2x4 {i}','Battery B') for i in range(1,5))}
    report=dict(inputs=hashes,ring15_sha256=m.digest(SOURCE),threshold_mm3=m.EPS,
                new_solids=len(new),modified_hosts=list(hosts),installed_including_references=len(final),
                interference_mm3=tests,battery=check,centres_mm=positions,gaps_mm=gaps,
                fastener_contacts_mm=contacts)
    save(HERE/'fit.json',report)
    print('Mounts',len(contacts),'contacts, gaps in mm',gaps,flush=True)


def viewer():
    lib=m.ROOT/'hardware/scripts/viewer_lib'
    tpl=(HERE/'view.in.html').read_text('utf8')
    js=(lib/'three.min.js').read_text('utf8')
    license=(lib/'three-LICENSE.txt').read_text('utf8')
    page=tpl.replace('<!--LIB-->','<script>/*'+license+'*/\n'+js+'\n</script>')
    (HERE/'index.html').write_text(page.replace('/*MODEL*/',CACHE.read_text('utf8')),encoding='utf8')


def pack():
    with ZipFile(HERE/'R1B-parts.zip','w',ZIP_DEFLATED) as bundle:
        for name in ('README.md','fit.json','parts.json','roundtrip.json','M7-retention.step','battery-step.json'):
            bundle.write(HERE/name,name)
        for title in CUSTOM:
            for file in sorted(DETAIL.glob(title+'.*')):
                bundle.write(file,'parts/'+file.name)


if __name__=='__main__':
    raw,_,_,h=m.load_context()
    items=dict(c.leaves(SOURCE))
    final,hosts,new=assemble(items,raw,h)
    rows=metadata(items,final,new)
    verify(items,raw,h,final,hosts,new)
    assembly_step(final,rows)
    # Single-part exports and the viewer share the verified STEP geometry.
    recovered=dict(c.leaves(STEP))
    battery_detail(recovered,rows)
    individual(recovered)
    mesh(final|recovered,rows)
    viewer()
    pack()
