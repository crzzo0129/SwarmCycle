"""Build the portable viewer from the secured STEP meshes and the isolated nut trial."""
from pathlib import Path
import base64
import csv
import hashlib
import json
import re

HERE = Path(__file__).resolve().parent
SW = HERE.parents[2] / 'solidworks'
TRIAL = HERE / 'nut_trial'


def digest(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def main():
    report = json.loads((TRIAL / 'check.json').read_bytes())
    if report['clashes'] or report['source_sha256'] != digest(HERE / 'R1B-secured.step'):
        raise ValueError('Refresh the nut trial against the saved STEP')
    source = (HERE / 'index.html').read_text('utf8')
    library = source.split('<script>', 1)[1].split('</script>', 1)[0]
    base = json.JSONDecoder().raw_decode(source.split('const data=', 1)[1])[0]
    new = json.loads((TRIAL / 'stack.json').read_bytes())
    with (SW / '电子舱_R1B/导入对应表.csv').open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.reader(f))[1:]
    component = {n: (a, code) for a, code, _, _, _, names in rows for n in names.split(' | ')}
    a06 = [r for r in rows if r[0]=='A06']
    assert len(a06) == 36 and sum(int(r[3]) for r in a06)==55
    assert not {n for n, pair in component.items() if pair[0]=='A06'} - {r['n'] for r in base}
    # A06 is complete. Only include relevant assembly context from A03/A05/A07.
    meshes = []
    for obj in base:
        name, g = obj['n'], obj['g']
        group, code = component.get(name, ('', ''))
        if group != 'A06' and not (g in ('frame','rim','support','tray','gate','keeper','bolts',
                                           'pack','forkfix','motorfix') or name.startswith('M2E:')):
            continue
        merge = 'original' if code in ('PIST', 'PIAD', 'R02') else 'shared'
        meshes.append(dict(obj, a=group, id=code or name, variant=merge))
    assert sum(r['variant']=='original' for r in meshes)==31
    assert len(new) == 45 and len({d['n'] for d in new})==45
    for obj in new:
        fork = obj['n']=='R02'
        meshes.append(dict(obj, a='A03' if fork else 'A06', id='R02' if fork else obj['n'][:2],
                           variant='trial'))
    for trial in (True,False):
        active = [m for m in meshes if m['variant']!=('original' if trial else 'trial')]
        assert len(active)==len({m['n'] for m in active})
    for m in meshes:
        assert m['c'].startswith('#') and len(m['v'])%3==len(m['i'])%3==0
        assert 0<=min(m['i'])<=max(m['i'])<len(m['v'])//3
    # Use the same geometry, colour convention and licensed Three.js as the exchange view.
    payload = json.dumps(meshes, ensure_ascii=False, separators=(',', ':')).replace('<', r'\u003c')
    page = (HERE / 'assembly.in').read_text(encoding='utf-8')
    page = re.sub(r'@@PNG:([a-z]+)@@', lambda m: 'data:image/png;base64,' +
                  base64.b64encode((HERE/'assembly_views'/(m[1]+'.png')).read_bytes()).decode(), page)
    page = page.replace('@@LIB@@', library).replace('@@DATA@@', payload)
    if '@@PNG:' in page:
        raise ValueError('Missing image')
    (HERE / 'assembly.html').write_text(page, encoding='utf8', newline='\n')
    print('A06 components', len(a06), 'viewer meshes with alternatives', len(meshes))


if __name__=='__main__':
    main()
