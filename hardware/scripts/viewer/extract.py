"""Read a resolved SOLIDWORKS assembly. No model is edited or saved."""
import csv
import json
from pathlib import Path

import numpy as np


def extract(doc, folder, cache):
    cache.mkdir(parents=True, exist_ok=True)
    with (folder / '整车装配索引.csv').open(encoding='utf-8-sig', newline='') as f:
        index = {r[3]: r for r in list(csv.reader(f))[1:]}
    meshes, poses, colors = {}, {}, {}
    for component in doc.GetComponents(False):
        file = Path(component.GetPathName)
        if file.suffix.lower() != '.sldprt':
            continue
        name = component.Name2
        group, code, path, _, *xyz = index[name]
        assert folder.parent / path == file and component.GetSuppression == 2
        transform = list(component.Transform2.ArrayData)
        assert transform[12] == 1 and np.allclose(np.array(transform[9:12])*1000, np.array(xyz[:3], float), atol=1e-5)
        poses[name] = transform[:9]
        if code in meshes:
            continue
        part = component.GetModelDoc2
        tri = np.array(part.GetTessTriangles(True), dtype=float).reshape(-1, 3) * 1000
        assert len(tri) and len(tri) % 3 == 0, code
        meshes[code] = tri
        colors[code] = list(part.MaterialPropertyValues or ())[:3]
    assert poses.keys() == index.keys()
    np.savez(cache / 'meshes.npz', **meshes)
    (cache / 'poses.json').write_text(json.dumps(poses, ensure_ascii=False), encoding='utf-8')
    (cache / 'colors.json').write_text(json.dumps(colors), encoding='utf-8')
    print('Meshes', len(meshes), 'instances', len(poses), 'triangles', sum(len(t)//3 for t in meshes.values()))


def main():
    """Export to a staging directory for review, keeping the published files intact."""
    import argparse
    import pythoncom
    import win32com.client as com

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', type=Path, help='Output directory for the viewer geometry and STEP')
    cache = parser.parse_args().cache.resolve()
    folder = Path(__file__).resolve().parents[2] / 'solidworks/整车'
    top = folder / 'SwarmCycle.SLDASM'
    step = cache / 'SwarmCycle.step'
    if step.exists():
        raise FileExistsError(f'Choose a fresh export folder: {step}')

    def status():
        return com.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)

    sw = com.DispatchEx('SldWorks.Application')
    if sw.GetDocumentCount:
        raise RuntimeError('Expected an empty SOLIDWORKS session')
    doc = None
    try:
        sw.Visible = False
        sw.CommandInProgress = True
        errors, warnings = status(), status()
        doc = sw.OpenDoc6(str(top), 2, 3, '', errors, warnings)  # silent, read-only
        if not doc or errors.value or Path(doc.GetPathName) != top:
            raise RuntimeError(f'OpenDoc6: {errors.value}, {warnings.value}')
        if not doc.ForceRebuild3(False):
            raise RuntimeError('Assembly rebuild failed')
        extract(doc, folder, cache)
        errors, warnings = status(), status()
        none = com.VARIANT(pythoncom.VT_DISPATCH, None)
        if not doc.Extension.SaveAs(str(step), 0, 1, none, errors, warnings) or errors.value:
            raise RuntimeError(f'STEP export: {errors.value}, {warnings.value}')
        print('STEP', step, step.stat().st_size, 'bytes')
    finally:
        sw.CommandInProgress = False
        if doc is not None:
            sw.CloseDoc(doc.GetTitle)
        if not sw.GetDocumentCount:
            sw.ExitApp()


if __name__ == '__main__':
    main()
