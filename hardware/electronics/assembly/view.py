"""Create the portable SwarmCycle electronics viewer from the actual assembly shapes."""
import json
from collections import Counter
from pathlib import Path
import re

from . import step

HERE = Path(__file__).resolve().parent
LIB = HERE.parents[1] / "scripts" / "viewer_lib"

# Reuse the packaging vocabulary, never the old mesh vectors. In particular
# R02, M7, the rim and several fasteners have kept their STEP names.
REMAP = {
    'tray': 'lid', 'support': 'lid', 'rim': 'frame', 'forkfix': 'frame',
    'dockfix': 'frame', 'motorfix': 'drive', 'pfix': 'pdb', 'dfix': 'pd',
    'cfix': 'can', 'ifix': 'imu', 'exit': 'roots',
}
PREFIX = {
    'Battery insert ': 'inserts', 'Battery gate ': 'bolts',
    'Edge rail ': 'rail', 'CAN ': 'can', 'IMU ': 'imu', 'PD ': 'pd',
    'PDB ': 'pdb', 'Drive ': 'drive', 'Fork ': 'frame', 'Roller ': 'frame',
    'Dock ': 'frame', 'Aux ': 'aux',
}


def group(name, old):
    if name == 'R02':
        return 'fork'
    if name == step.TRAY:
        return 'drawer'
    if re.match(r'B[0-9]+ / ', name):
        return 'board'
    if re.match(r'P[1-4] / ', name):
        return 'nut' if 'nut' in name else 'bolt'
    if name in old:
        key = old[name]['group']
        return REMAP.get(key, key)
    for prefix, key in PREFIX.items():
        if name.startswith(prefix):
            return key
    raise KeyError(f'Assign a viewer group for {name}')


def write(items, colors, codes):
    license_text = (LIB / 'three-LICENSE.txt').read_text('utf8')
    library = '/*' + license_text + '*/\n' + (LIB / 'three.min.js').read_text('utf8')
    old = step.metadata()
    meshes = []
    for name, shape in items.items():
        g = group(name, old)
        code = codes.get(name) or name
        if name.startswith(('Band ', 'Battery tapped strip ', 'Battery keeper ')) or code in ('PIST', 'PIAD'):
            raise ValueError(f'Obsolete hardware in electronic assembly: {name}')
        color = colors.get(name) or old.get(name, {}).get('color', '#798ea2')
        geometry = step.mesh(shape)
        if not re.fullmatch(r'#[\da-fA-F]{6}', color):
            raise ValueError((name, color))
        if not 0 <= min(geometry['i']) <= max(geometry['i']) < len(geometry['v'])//3:
            raise ValueError(name)
        meshes.append(dict(n=name, g=g, id=code, c=color, **geometry))
    totals = Counter(d['g'] for d in meshes)
    for g, number in dict(rail=2, bolt=4, nut=4, fork=1, bolts=4, inserts=4,
                          gate=1, drawer=1, pack=2, roots=9).items():
        if totals[g] != number:
            raise ValueError((g, totals[g], number))
    payload = json.dumps(meshes, ensure_ascii=False, separators=(',', ':')).replace('<', r'\u003c')
    page = (HERE / 'view.in').read_text('utf8').replace('@@LIB@@', library).replace('@@DATA@@', payload)
    target = HERE / 'index.html'
    target.write_text(page, encoding='utf8', newline='\n')
    return target
