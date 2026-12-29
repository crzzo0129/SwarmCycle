"""Reopen saved parts and edit real driving dimensions without saving the experiments."""
from __future__ import annotations

from collections import Counter
import hashlib
import json
from pathlib import Path
import traceback

import pythoncom
import win32com.client as com

from .native import feature_chain, dimensions


def i4():
    return com.VARIANT(pythoncom.VT_I4|pythoncom.VT_BYREF,0)


def open_doc(sw, path, kind=1):
    er, warn = i4(),i4()
    d = sw.OpenDoc6(str(Path(path).resolve()),kind,1,"",er,warn)
    if d is None or er.value:
        raise RuntimeError((path,er.value,warn.value))
    if Path(d.GetPathName).resolve()!=Path(path).resolve():
        raise RuntimeError(f"Unexpected loaded path {d.GetPathName}")
    return d,warn.value


def errors(f):
    flag = com.VARIANT(pythoncom.VT_BOOL|pythoncom.VT_BYREF,False)
    code = f.GetErrorCode2(flag)
    if code or flag.value:
        raise RuntimeError((f.Name,f.GetTypeName2,code,flag.value))


def collect(doc):
    profiles, features, dims = {},[],{}
    for f in feature_chain(doc.FirstFeature):
        typ, name = f.GetTypeName2,f.Name
        if typ in ("Imported","ImportedBody","BaseBody","MeshBody","GraphicsBody","Reference"):
            raise RuntimeError(f"Non-native {typ} in {doc.GetTitle}")
        if typ in ("ProfileFeature","3DProfileFeature"):
            sk = f.GetSpecificFeature2
            parts = sk.GetSketchSegments or []
            drawing = [obj for obj in parts if not obj.ConstructionGeometry]
            relations = sk.RelationManager.GetRelations(0) or []
            profiles[name] = {
                "status":sk.GetConstrainedStatus, "type":typ, "segments":len(drawing),
                "arcs":sum(1 for s in drawing if s.GetType==1 and not s.IsCircle),
                "circles":sum(1 for s in drawing if s.GetType==1 and s.IsCircle),
                "tangencies":sum(r.GetRelationType==6 for r in relations)}
        elif name[0].isdigit():
            features.append((name,typ))
        elif name!="线道径向基准面":
            continue
        errors(f)
        for d in dimensions(f):
            k = d.Name+"@"+name
            if k in dims:
                raise RuntimeError("Repeated parameter "+k)
            dims[k] = [round(d.SystemValue,12),d.DrivenState]
    return profiles,features,dims


def volume(doc, expected):
    bodies = doc.GetBodies2(0,False) or []
    if len(bodies)!=expected:
        raise RuntimeError(f"{doc.GetTitle}: {len(bodies)} bodies; expected {expected}")
    return sum(b.GetMassProperties(1.)[3]*1.e9 for b in bodies)


def rebuild(doc, expected):
    if not doc.ForceRebuild3(False):
        raise RuntimeError("Rebuild failed for " + doc.GetTitle)
    for f in feature_chain(doc.FirstFeature):
        if f.Name[0].isdigit() or f.GetTypeName2 in ("ProfileFeature","3DProfileFeature"):
            errors(f)
    return volume(doc,expected)


def trial(doc, spec, key, shift):
    d = doc.Parameter(key)
    before = d.SystemValue
    volume0 = volume(doc,spec.bodies)
    new = before + shift/1000.
    rc = d.SetSystemValue3(new,1,None)
    if rc!=0:
        raise RuntimeError((key,rc))
    vol = rebuild(doc,spec.bodies)
    if abs(d.SystemValue-new)>1.e-8 or abs(vol-volume0)<1.e-6:
        raise RuntimeError(f"{key} did not drive the body: {vol} vs {volume0}")
    return {"name":key, "from_mm":round(before*1000,7), "to_mm":round(new*1000,7),
            "edited_mm3":round(vol,6)}


def sample(doc,path):
    img = Path(path).resolve()
    img.parent.mkdir(exist_ok=True,parents=True)
    if not doc.SaveBMP(str(img),760,536) or not img.is_file():
        raise RuntimeError("Preview of "+doc.GetTitle)


def audit_one(sw,spec,folder,scratch):
    native = folder/spec.path
    digest = hashlib.sha256(native.read_bytes()).hexdigest()
    doc,warnings = open_doc(sw,native)
    try:
        vol = rebuild(doc,spec.bodies)
        sk,feat,dims = collect(doc)
        if not sk or not feat or spec.target not in dims:
            raise RuntimeError(f"{spec.key} missing {spec.target}")
        for name,row in sk.items():
            if row["status"]!=3 and not (spec.folder.startswith(("04_","05_"))
                                        and row["status"]==2):
                raise RuntimeError(f"{spec.key} {name} state {row['status']}")
        surfaces = Counter(face.GetSurface.Identity for body in doc.GetBodies2(0,False)
                           for face in body.GetFaces())
        visible = [f.Name for f in feature_chain(doc.FirstFeature)
                   if f.GetTypeName2 in ("RefAxis","RefPlane","ProfileFeature","3DProfileFeature")
                   and f.Visible==2]
        sample(doc,scratch/"shots"/(spec.key+".bmp"))
        data = {"id":spec.key, "file":spec.path.as_posix(),"version":sw.RevisionNumber,
                "surface_kinds":dict(surfaces),"visible_references":visible,
                "sha256":digest, "warnings":warnings,"volume":round(vol,7),
                "bodies":spec.bodies,"features":feat,"sketches":sk,"dims":dims,
                "equations":doc.GetEquationMgr.GetCount,
                "links":[doc.GetEquationMgr.Equation(i) for i in range(doc.GetEquationMgr.GetCount)]}
        # Export only the unchanged, independently reopened model.
        doc.ClearSelection2(True)
        step = (scratch/(spec.key+".step")).resolve()
        rc = doc.SaveAs3(str(step),0,2)
        if rc or not step.is_file():
            raise RuntimeError(f"{spec.key} STEP write {rc}")
        data["edit"] = trial(doc,spec,spec.target,spec.change)
    finally:
        sw.CloseDoc(doc.GetTitle)
    if digest!=hashlib.sha256(native.read_bytes()).hexdigest():
        raise RuntimeError("Source changed during edit")
    (scratch/(spec.key+".json")).write_text(
        json.dumps(data,ensure_ascii=False,indent=1),encoding="utf-8")
    return data


def review(sw, specs, folder, scratch):
    scratch.mkdir(parents=True,exist_ok=True)
    failed = []
    for spec in specs:
        try:
            data = audit_one(sw,spec,folder,scratch)
            print("PASS",spec.key,len(data["features"]),len(data["sketches"]),
                  len(data["dims"]),data["warnings"],flush=True)
        except Exception:
            failed.append(spec.key)
            traceback.print_exc()
    if failed:
        raise RuntimeError(failed)

