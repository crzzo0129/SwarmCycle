"""Rebuild the SwarmCycle electronics assembly from the retained reference STEP, millimetres."""
import hashlib, json, sys
from pathlib import Path
from collections import defaultdict
from . import step

HERE=Path(__file__).resolve().parent
SW=HERE.parents[1]/'solidworks'
STEP=HERE/'SwarmCycle_Electronics.step'
OUT=SW/'整车'
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def meta():
    rows=step.metadata()
    colors={name:r['color'] for name,r in rows.items()}
    codes={name:r['code'] for name,r in rows.items() if r['code']}
    return colors,codes

def groups(items):
    colors,codes=meta()
    updated={}
    def put(group, code, desc, pref, col=None):
        names=[k for k in items if (k==pref if type(pref)==str else pref(k))]
        assert names,code
        for k in names:
            codes[k]='RB-'+code
            colors[k]=col or colors.get(k,'#98aabc')
        updated['RB-'+code]=(group,desc,names)
    def starts(s):return lambda k:k.startswith(s)
    gold='#d79c43'
    steel='#687f97'
    put('A03','M6','环框与热熔座',step.RIM)
    put('A03','M7','前抽托盘',step.TRAY,'#56849e')
    put('A03','M7G','前挡板',step.GATE)
    put('A03','M7S','挡板圆柱头M3x8',starts('Battery gate M3x8'),steel)
    put('A03','M7I','挡板热熔M3',starts('Battery insert M3'),gold)
    put('A03','R02','右叉主控通孔','R02')
    put('A03','L02','左叉圆柱头座','L02')
    put('A05','M2D','驱动板方母座','Drive M2D keyed adapter')
    put('A05','M2S','驱动板圆柱头M3x6',lambda n:n.startswith('Drive PCB') and n.endswith('M3x6'),steel)
    put('A05','M2N','驱动板方螺母M3',lambda n:n.endswith('M3 square nut'),gold)
    put('A06','PIS','主控圆柱头M2.5x30',lambda n:n.endswith(' / bolt M2.5x30'),'#4b6482')
    put('A06','PIN','主控六角螺母M2.5',lambda n:n.endswith(' / nut M2.5'),gold)
    put('A06','RA','开口边梁',starts('Edge rail '),'#2daaa3')
    for code,name,model in [('CANL','CAN下夹','CAN cradle bottom'),('CANU','CAN上夹','CAN cradle top'),
             ('BUCL','降压下夹','PD lower cradle'),('BUCU','降压上夹','PD upper keeper'),
             ('IMUC','IMU座','IMU pocket')]:
        put('A06',code,name,model)
    for code,name,start,dim in [('PDB','分电板','PDB','M2x5'),('BUC','降压','PD','M2x5'),
                                 ('CAN','总线','CAN','M2.5x8'),('IMU','惯导','IMU','M2.5x10')]:
        put('A06',code+'S',name+'圆柱头'+dim,starts(start+(' board ' if code=='PDB' else ' ')+dim),steel)
        put('A06',code+'I',name+'热熔'+dim.split('x')[0],starts(start+' insert '),gold)
    put('A06','CAN','CANable_V1.0',starts('CANable / '))
    put('A06','CANW','CAN夹座衬片组',lambda k:k.startswith(('CAN back liner ','CAN face liner ')))
    put('A06','CON','接口插头预留',lambda k:codes.get(k)=='CON')
    put('A06','BUCK','降压模块带背壳58x44',starts('PD / '))
    put('A06','WHP','分电板四路供电',lambda k:codes.get(k)=='WHP')
    put('A06','WHB','总线与电池线束',lambda k:codes.get(k)=='WHB')
    return {k:colors.get(k,'#8592a4') for k in items},{k:codes.get(k,'') for k in items},updated

def run():
    from .reference import c, REF, export, layout
    from . import primary, fittings, pdb_mount, battery, drive_nuts
    base=dict(c.leaves(REF))
    assert len(base)==359
    items=base.copy()
    report={'reference':sha(REF)}
    removed=set()
    for module in (primary,fittings,pdb_mount,drive_nuts,battery):
        print('building',module.__name__,flush=True)
        drop,add,report[module.__name__.split('.')[-1]]=module.build(items)
        assert set(drop)<=items.keys() and not (add.keys() & (items.keys()-set(drop)))
        items={k:g for k,g in items.items() if k not in drop}|add
        removed.update(drop)
    colors,codes,updated=groups(items)
    old=meta()[1]
    dropcodes={old[k] for k in removed}
    touched={n for _,_,names in updated.values() for n in names}
    expected={k for k in items if old.get(k) in dropcodes or k not in base}
    assert touched==expected,touched ^ expected
    report['replace']=sorted(dropcodes)
    report['solids_or_sets']=len(items)
    new={k:g for k,g in items.items() if k in touched}
    fixed={k:g for k,g in items.items() if k not in touched}
    report['conflicts_mm3']=layout.clashes(new)+layout.clashes(new,fixed)
    assert not report['conflicts_mm3'],report['conflicts_mm3']
    print('exporting',len(items),'items',flush=True)
    tree=defaultdict(list)
    for k,g in items.items():
        shade=colors[k].lstrip('#')
        export.COL[shade]=shade
        tree[codes[k] or 'Context'].append((k,g,shade))
    report['export']=export.write(STEP,tree,purpose='Assembly')
    report['sha256']=sha(STEP)
    (HERE/'check.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n','utf8')
    return items

if __name__=='__main__':
    if ('--reuse' not in sys.argv or '--sw' in sys.argv or '--print' in sys.argv) and not (
            HERE.parents[2] / 'archive/hardware/electronics/r1b_layout/secured').is_dir():
        raise SystemExit('参数化重建需要 hardware-history 分支的 archive/，详见电子总装 README。'
                         '只刷新展示请使用 --reuse --view。')
    items=run() if '--reuse' not in sys.argv else step.read(STEP)
    colors,codes,parts=groups(items)
    if '--sw' in sys.argv:
        from . import native
        native.prepare(items,colors,parts)
    if '--view' in sys.argv:
        from . import view
        view.write(items,colors,codes)
    if '--print' in sys.argv:
        from . import prints
        prints.write(items)
