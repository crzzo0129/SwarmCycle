"""Publish the checked assembly index from a completed native validation."""
import csv
import hashlib
import json
from collections import Counter, defaultdict
from pathlib import Path

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
SW=ROOT/'hardware/solidworks'
OUT=SW/'整车'
MASTER=OUT/'SwarmCycle.SLDASM'
WORK=ROOT/'tmp/sw_direct'

def read(name):
    return json.loads((WORK/name).read_bytes())

def digest(f):
    return hashlib.sha256(f.read_bytes()).hexdigest()

def table(filename,rows):
    with (OUT/filename).open('w',encoding='utf-8-sig',newline='') as stream:
        csv.writer(stream).writerows(rows)

def publish():
    checks=json.loads((HERE/'check.json').read_bytes())
    assert digest(HERE/'SwarmCycle_Electronics.step')==checks['sha256']
    assert not checks['conflicts_mm3'] and not read('interference.json') and not read('motion-errors.json')
    status=read('open.json')
    assert not any(status.values()),status
    placed=read('ALL-placed.json')
    parts=read('parts.json')
    top=read('top-placed.json')
    motion=read('moved.json')
    files=read('native-refs.json')
    expected=read('motions.json')
    assert len(placed)==len(motion)==len(expected)
    assert {r['name'] for r in placed}==motion.keys()
    assert all(max(abs(x-y) for x,y in zip(v,expected[k]))<.0001 for k,v in motion.items())
    assert all(digest(SW/path)==sha for path,sha in read('original-hashes.json').items())
    assert all(r['supp']!=0 for r in placed+top)
    assert all(r['part'] not in checks['replace'] for r in placed)
    assert all(r['path'] in files for r in placed+top)
    assert len(top)==9 and len(read('steps.json'))==45
    model={}
    for code,part in parts.items():
        check=read('converted/'+code+'.json')
        assert check['sha256']==digest(SW/part['path'])
        assert sum(r['path']==part['path'] for r in placed)==len(part['pose'])
        model[code]=check
    index=[['分组','件号','文件（相对 solidworks）','装配实例','X_mm','Y_mm','Z_mm','爆炸位移X_mm','爆炸位移Y_mm','爆炸位移Z_mm']]
    bom=[['件号','名称','实例数','所在分组','文件（相对 solidworks）']]
    groups=defaultdict(list)
    for r in sorted(placed,key=lambda r:r['name']):
        g=r['name'].split('_')[0]
        groups[r['path']].append((g,r['part']))
        index.append([g,r['part'],r['path'],r['name'],*[round(x*1000,6) for x in r['tr'][9:12]],*motion[r['name']]])
    for p,occ in sorted(groups.items(),key=lambda entry:entry[1][0][1]):
        code=occ[0][1]
        name=Path(p).stem.partition('_')[2] or Path(p).stem
        bom.append([code,name,len(occ),' / '.join(sorted(set(r[0] for r in occ))),p])
    table('整车装配索引.csv',index)
    table('整车零件清单.csv',bom)
    table('爆炸步骤.csv',[['序号','动作','数量','方向','位移_mm']]+
          [[i,row['label'].partition('_')[2],len(row['names']),('-' if row['reverse'] else '+')+'XYZ'[row['axis']],row['mm']]
           for i,row in enumerate(read('steps.json'),1)])
    result={'assembly':MASTER.relative_to(SW).as_posix(),'sha256':digest(MASTER),'electronic_step_sha256':checks['sha256'],
            'open':status,'instances':len(placed),'unique_files':len(groups),'linked_files':len(files),
            'groups':dict(Counter(r[0] for r in index[1:])),'revised_files':len(parts),
            'revised_instances':sum(len(q['pose']) for q in parts.values()),
            'explode_steps':len(read('steps.json')),'verified_exploded_positions':len(motion),
            'interferences':read('interference.json'),
            'scope':'SolidWorks 2025，合拢重建。包含隐藏体，排除相切和同一多实体零件内部。爆炸偏移单独验证。未验证实物公差、线束变形和承载。',
            'linked_sha256':{name:digest(SW/name) for name in sorted(files)},
            'converted':model}
    (OUT/'整车校核.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n','utf8')
    print({k:v for k,v in result.items() if k not in ['linked_sha256','converted','scope']})

if __name__=='__main__':
    publish()
