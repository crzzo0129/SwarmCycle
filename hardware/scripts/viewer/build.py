"""Build the shared offline geometry and the vehicle viewer from a resolved assembly."""
import argparse
import base64
import csv
import json
from pathlib import Path


HERE = Path(__file__).resolve().parent
HW = HERE.parents[1]
OUT = HW / 'cad'
VEHICLE = HW / 'solidworks/整车'
# Imported multi-body parts without a single native display colour.
COLORS = {
    'MF-025K': '8b9daf', 'M2A': '527487', 'M6DB': 'dca45e', 'D23': '495767',
    'WHM': '394756', 'M7L': '9b4741', 'MF-046': '1e7561', 'MF-042': '33876b',
    'RB-CAN': '286456', 'RB-CON': 'eaad48', 'RB-WHP': 'bb4f3c', 'RB-WHB': '425263',
    'M2E': '317570', 'M2W': 'ecdec8', 'RB-BUCK': '333f4e', 'BUCW': 'ecd6b4',
}


def rows(name):
    with (VEHICLE / name).open(encoding='utf-8-sig', newline='') as f:
        return list(csv.reader(f))[1:]


def load(p):
    return json.loads(p.read_bytes())


def encode(vertices, faces):
    import numpy as np

    # Per-part quantization keeps small details visible on the full assembly.
    low = vertices.min(axis=0)
    extent = np.maximum(np.ptp(vertices, axis=0), 1e-6)
    xyz = np.rint((vertices-low)*65535/extent).astype('<u2')
    assert len(xyz) < 65536
    packed = xyz.tobytes() + faces.astype('<u2').tobytes()
    return [len(xyz), low.tolist(), extent.tolist(), base64.b64encode(packed).decode('ascii')]


def build(cache):
    import fast_simplification
    import numpy as np

    poses = load(cache / 'poses.json')
    colors = load(cache / 'colors.json')
    inventory = rows('整车零件清单.csv')
    arrays = np.load(cache / 'meshes.npz')
    models = {}
    counts = np.zeros(2, int)
    for code, label, qty, _, _ in inventory:
        xyz, idx = np.unique(arrays[code].round(5), axis=0, return_inverse=True)
        faces = idx.reshape(-1, 3).astype(np.int32)
        color = COLORS.get(code) or ''.join('%02x' % round(i*255) for i in colors[code])
        # Decimate each unique part once. Repeated fasteners reuse their geometry.
        target = max(24, min(1600, int(0.085 * len(faces))))
        if code in ('RB-M6', 'W01', 'MF-028'):
            target = max(target, 560)
        if code != 'W01' and target < len(faces):
            v, f = fast_simplification.simplify(xyz, faces, target_count=target)
            # Never expand the envelope of a CAD part during simplification.
            v = np.clip(v, xyz.min(axis=0), xyz.max(axis=0))
        else:
            v, f = xyz, faces
        if not len(f):
            v, f = xyz, faces
        counts += np.array([len(faces), len(f)]) * int(qty)
        models[code] = [label, color, encode(xyz, faces), encode(v, f)]
    print('Triangles per vehicle, full and simplified', counts)
    instances = []
    for group, code, _, key, *offsets in rows('整车装配索引.csv'):
        instances.append([group, code, list(map(float, offsets[:3])), poses[key], offsets[3:]])
    assert len(poses) == len(instances)
    motions = load(VEHICLE / '爆炸分组.json')
    steps = []
    for (_, label, qty, _, _), (axis, amount, members) in zip(rows('爆炸步骤.csv'), motions, strict=True):
        assert int(qty) == len(members)
        steps.append([label, axis, amount, members])
    for i, instance in enumerate(instances):
        xyz = [sum(d for _, a, d, ids in steps if a == j and i in ids) for j in range(3)]
        assert xyz == list(map(float, instance.pop()))
    data = json.dumps([models, instances, steps], ensure_ascii=False, separators=(',', ':'))
    OUT.mkdir(exist_ok=True)
    lib = (HERE / 'model.in.js').read_text('utf-8-sig')
    (OUT / 'SwarmCycle.js').write_text(lib.replace('/*CAD*/', data), 'utf-8', newline='\n')


def page():
    tpl = (HERE / 'index.in').read_text('utf-8-sig')
    three = (HERE.parent / 'viewer_lib/three.min.js').read_text('utf-8-sig')
    (OUT / 'index.html').write_text(tpl.replace('/* THREE */', three), 'utf8', newline='\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', type=Path, help='Rebuild meshes from a SOLIDWORKS export cache')
    args = parser.parse_args()
    if args.cache:
        build(args.cache)
    page()
