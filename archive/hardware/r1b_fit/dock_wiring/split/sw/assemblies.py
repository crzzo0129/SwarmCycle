"""Static placement references assembled entirely from the supplied SLDPRTs.

No user documents may be open in this COM instance. The mechanical modules
are reusable local subassemblies. The side module is used twice, rolled on R.
"""
from __future__ import annotations

import json
from pathlib import Path
from collections import Counter

import pythoncom

from hardware.scripts.solidworks.sw_api import SWContext

from . import catalog as cat, layout
from .audit import open_doc, errors, sample, i4
from .native import feature_chain, present

TITLES = {
    "back":"01_后座机械试装",
    "nose":"02_前座机械试装",
    "side":"03_侧座机械试装_左右通用",
    "all":"00_四向分体磁座_标准走线",
    "service":"04_四向分体磁座_留线20mm",
}
SUBS = {"back":"rear","nose":"front","side":"left"}


def assembly_path(out,code):
    return out/cat.ASSY/(TITLES[code]+".SLDASM")


def file_index(out):
    return {**{x.key:out/x.path for x in cat.catalogue()},
            **{key:assembly_path(out,key) for key in TITLES}}


def contents(code):
    if code in SUBS:
        return layout.dock(SUBS[code],local=True)
    return [
        layout.Item("REF-M6",(),(0,0,295.)),
        layout.Item("back",(),(-90,0,295.),180),
        layout.Item("nose",(),(90,0,295.)),
        layout.Item("side",(),(0,-77,295.),-90),
        layout.Item("side",(),(0,77,295.),90,180),
    ] + layout.electronics()[1:] + layout.leads(code=="service")


def expected(item):
    return tuple(SWContext.transform_array(*item.transform()).value)


def delta(vec,want):
    return max(abs(float(a)-b) for a,b in zip(vec[:13],want[:13]))


def closed_start(sw):
    if sw.GetDocumentCount:
        raise RuntimeError("Use a separate empty instance for assembly creation.")


def close_owned(sw,out):
    """Only close files loaded from this generated package."""
    for d in list(sw.GetDocuments or []):
        path = d.GetPathName
        if path and Path(path).resolve().is_relative_to(out.resolve()):
            sw.CloseDoc(d.GetTitle)


def add(doc,path,pose):
    comp = doc.AddComponent5(str(path.resolve()),0,"",False,"",0.,0.,0.)
    if comp is None:
        raise RuntimeError("Cannot insert "+str(path))
    def select():
        doc.ClearSelection2(True)
        if not comp.Select4(False,pythoncom.Nothing,False):
            raise RuntimeError("Cannot select "+comp.Name2)
    if comp.IsFixed:
        select()
        doc.UnfixComponent()
    doc.ClearSelection2(True)
    transform = comp.Transform2
    transform.ArrayData = SWContext.transform_array(*pose.transform())
    comp.Transform2 = transform
    select()
    doc.FixComponent()
    doc.ClearSelection2(True)
    if not comp.IsFixed or delta(comp.Transform2.ArrayData,expected(pose))>1.e-8:
        raise RuntimeError((path,comp.IsFixed,comp.Transform2.ArrayData,expected(pose)))
    return comp


def insert(sw,out,code):
    closed_start(sw)
    index = file_index(out)
    poses = contents(code)
    filename = index[code]
    filename.parent.mkdir(exist_ok=True,parents=True)
    doc = None
    try:
        for k in dict.fromkeys(i.key for i in poses):
            src = index[k]
            _,warn = open_doc(sw,src,2 if k in SUBS else 1)
            if warn:
                print("Load",k,warn,flush=True)
        template = Path(sw.GetUserPreferenceStringValue(9))
        if not template.is_file():
            template = Path(sw.GetUserPreferenceStringValue(8)).with_name("gb_assembly.asmdot")
        if not template.is_file():
            raise FileNotFoundError(template)
        doc = sw.NewDocument(str(template),0,0.,0.)
        if doc is None:
            raise RuntimeError("Assembly template")
        instances = [(i.key,add(doc,index[i.key],i)) for i in poses]
        if code in SUBS:
            create_explosion(doc,code,instances)
        props = doc.Extension.CustomPropertyManager("")
        props.Add3("名称",30,TITLES[code],1)
        props.Add3("用途",30,"固定位置试装参考，夹角为零。编辑源零件后重建。",1)
        props.Add3("单位",30,"mm",1)
        if not doc.ForceRebuild3(False):
            raise RuntimeError("Assembly rebuild "+code)
        present(doc,code)
        rc = doc.SaveAs3(str(filename.resolve()),0,2)
        if rc or not filename.is_file():
            raise RuntimeError((filename,rc))
        print("Saved",code,doc.GetComponentCount(True),flush=True)
    finally:
        if doc is not None:
            sw.CloseDoc(doc.GetTitle)
        close_owned(sw,out)


def verify(sw,out,code,scratch=None):
    closed_start(sw)
    index = file_index(out)
    reverse = {str(path.resolve()).casefold():key for key,path in index.items()}
    doc,warn = open_doc(sw,index[code],2)
    try:
        if not doc.ForceRebuild3(False):
            raise RuntimeError("Assembly rebuild "+code)
        top = list(doc.GetComponents(True))
        components = list(doc.GetComponents(False))
        parts = []
        subassemblies = Counter()
        for c in components:
            reference = c.GetModelDoc2
            if reference is None or c.GetSuppression==0:
                raise RuntimeError((code,"unresolved",c.Name2,c.GetPathName))
            loaded = Path(reference.GetPathName).resolve()
            k = reverse.get(str(loaded).casefold())
            if k is None or Path(c.GetPathName).resolve()!=loaded:
                raise RuntimeError((code,"reference outside package",c.Name2,c.GetPathName,str(loaded)))
            if k in SUBS:
                subassemblies[k] += 1
            else:
                parts.append(c)
        if subassemblies!=Counter(i.key for i in contents(code) if i.key in SUBS):
            raise RuntimeError((code,"subassembly references",dict(subassemblies)))
        for f in feature_chain(doc.FirstFeature):
            if f.GetTypeName2=="Reference":
                errors(f)
        if not all(c.IsFixed for c in top):
            raise RuntimeError(code+" has floating components")
        wanted = contents(code) if code in SUBS else layout.all_items(code=="service")
        by_key = {}
        for i in wanted:
            by_key.setdefault(i.key,[]).append(expected(i))
        worst = 0.
        for comp in parts:
            k = reverse.get(str(Path(comp.GetPathName).resolve()).casefold())
            mat = comp.GetTotalTransform(False).ArrayData
            options = by_key[k]
            match = min(options,key=lambda m:delta(mat,m))
            diff = delta(mat,match)
            worst = max(worst,diff)
            if diff>1.e-7:
                raise RuntimeError((code,k,comp.Name2,diff,mat,match))
            options.remove(match)
        if any(by_key.values()) or len(top)!=len(contents(code)):
            raise RuntimeError((code,"missing",[(k,len(v)) for k,v in by_key.items() if v]))
        if scratch:
            sample(doc,scratch/"shots"/("ASM-"+code+".bmp"))
        steps = proof_explosion(doc,code,scratch) if code in SUBS else 0
        return {"name":code,"explode_steps":steps,"file":str(index[code].relative_to(out).as_posix()),
                "warnings":warn,"top":len(top),"parts":len(parts),"transform_error":worst}
    finally:
        sw.CloseDoc(doc.GetTitle)
        close_owned(sw,out)


def refresh(sw,out,code):
    """Clear a stale parent after a sibling assembly updated a component's save stamp."""
    closed_start(sw)
    doc,warning = open_doc(sw,assembly_path(out,code),2)
    try:
        if not warning:
            return
        if warning!=32 or not doc.ForceRebuild3(True):
            raise RuntimeError((code,"reopen",warning))
        for comp in doc.GetComponents(False):
            ref = comp.GetModelDoc2
            if ref is None or not Path(ref.GetPathName).resolve().is_relative_to(out.resolve()):
                raise RuntimeError((code,"unresolved or external reference",comp.Name2))
        err,warn = i4(),i4()
        # Save only the assembly. Saving children again can invalidate a sibling.
        if not doc.Save3(1,err,warn) or err.value or warn.value or doc.Extension.NeedsRebuild2:
            raise RuntimeError((code,"save",err.value,warn.value))
    finally:
        sw.CloseDoc(doc.GetTitle)
        close_owned(sw,out)


def run(sw,out,scratch,which=None,create=True):
    codes = list(which or TITLES)
    if create:
        for code in codes:
            insert(sw,out,code)
        for code in codes:
            refresh(sw,out,code)
    results = []
    for code in codes:
        row = verify(sw,out,code,scratch)
        print(row,flush=True)
        results.append(row)
    (scratch/"assemblies.json").write_text(json.dumps(results,ensure_ascii=False,indent=1),encoding="utf-8")
    return results


def explosion(code):
    """Identification sequence, independent of the default assembled transform."""
    steps = []
    rear = code=="back"
    seat = {"back":"MF-057B","nose":"MF-055B","side":"MF-054B"}[code]
    magnet = {"P34-A","P34-B","P34-C"}
    back = {"M4-08" if rear else "M4-10"}
    cartridge = {seat,"M3-INS"} | magnet | back
    if rear:
        steps += [
            ("挡圈包络",{"MF-060R"},2,-18),
            ("拔出销轴",{"MF-059B"},2,40),
            ("移开摆头",cartridge|{"MF-057A","MF-058A","M3-10"},0,44),
            ("滑出衬套",{"MF-058A"},2,-27)]
    steps += [
        ("分体连接螺钉",{"M3-10"},0,-16),
        ("磁座与连杆分离",cartridge,0,38),
        ("嵌件位置",{"M3-INS"},0,-11),
        ("背锁螺钉",back,0,-21),
        ("吸盘与磁座分离",magnet,0,47 if code=="nose" else 34),
        ("法兰螺钉",{"M4-FL"},0,14)]
    return steps


def create_explosion(doc,code,instances):
    cfg = doc.GetActiveConfiguration
    if not doc.CreateExplodedView:
        raise RuntimeError("Cannot create exploded view")
    # The GB assembly template creates an empty zero-length first step.
    while cfg.GetNumberOfExplodeSteps:
        step = cfg.GetExplodeStep(0)
        if abs(step.ExplodeDistance)>1.e-12 or not cfg.DeleteExplodeStep(step.Name):
            raise RuntimeError("Unexpected initial explode step")
    view_name, = doc.GetExplodedViewNames2(cfg.Name)
    data = doc.SelectionManager.CreateSelectData
    data.Mark = 1
    for number,(label,group,axis,dist) in enumerate(explosion(code),1):
        doc.ClearSelection2(True)
        selected = []
        for k,comp in instances:
            if k in group:
                if not comp.Select4(True,data,False):
                    raise RuntimeError("Select "+comp.Name2)
                selected.append(k)
        if set(selected)!=group:
            raise RuntimeError((label,group,selected))
        err = i4()
        step = cfg.AddExplodeStep2(abs(dist)*.001,axis,dist<0,0.,0,False,False,False,err)
        if step is None or err.value:
            raise RuntimeError((code,label,err.value))
        step.Name = f"{number:02d} {label}"
    doc.ClearSelection2(True)
    if not doc.ShowExploded2(False,view_name):
        raise RuntimeError("Collapse new view")
    if cfg.GetNumberOfExplodeSteps!=len(explosion(code)):
        raise RuntimeError("Explosion step count")


def proof_explosion(doc,code,scratch):
    cfg = doc.GetActiveConfiguration
    count = cfg.GetNumberOfExplodeSteps
    if count!=len(explosion(code)):
        raise RuntimeError(f"{code} re-opened with {count} explode steps")
    view_name, = doc.GetExplodedViewNames2(cfg.Name)
    original = {c.Name2:c.Transform2.ArrayData for c in doc.GetComponents(True)}
    if not doc.ShowExploded2(True,view_name):
        raise RuntimeError("Open explode state")
    doc.ForceRebuild3(False)
    present(doc,code)
    moved = 0
    for c in doc.GetComponents(True):
        a = c.Transform2.ArrayData
        b = original[c.Name2]
        if delta(a,b)>1.e-5:
            moved += 1
    if scratch:
        sample(doc,scratch/"shots"/("EXP-"+code+".bmp"))
    if moved!=len(original)-1 or not doc.ShowExploded2(False,view_name):
        raise RuntimeError(("Exploded movement",moved,len(original)))
    doc.ForceRebuild3(False)
    for c in doc.GetComponents(True):
        if delta(c.Transform2.ArrayData,original[c.Name2])>1.e-8:
            raise RuntimeError("Exploded position retained "+c.Name2)
    print("Exploded",code,count,moved,flush=True)
    return count

