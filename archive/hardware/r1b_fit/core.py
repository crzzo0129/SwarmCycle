"""R1B fit study. All solids use vehicle coordinates, millimetres and grams."""
from pathlib import Path
import sys, json, math, hashlib
from dataclasses import dataclass
from functools import lru_cache
import numpy as np

D = Path(__file__).resolve().parent
HW = D.parent
sys.path.insert(0, str(HW/'scripts'))
import build as b
from OCP.STEPCAFControl import STEPCAFControl_Reader
import OCP.TDF
if not hasattr(OCP.TDF,'TDF_LabelSequence'):  # OCP 8 moved the sequence alias.
    from OCP.collections import Sequence_TDF_Label
    OCP.TDF.TDF_LabelSequence=Sequence_TDF_Label
from magnetic_flat import build_magnetic_flat as old
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

b.configure_flywheel_transmission(20,40,273,8)
R1 = HW/'cad/SwarmCycle_R1B_magnetic_flat.step'
MAG = HW.parents[1] / 'hardware'/'electronics/mag4/Mag4.step'
BOM = HW/'cad/mass_properties.json'
original = json.loads(BOM.read_text(encoding='utf-8'))['after']
box,cut,fuse,cyl,move=b.box,b.cut,b.fuse,b.cylinder,old.place
bb=lru_cache(None)(b.shape_bounds)
vol=lru_cache(None)(b.volume)
def save(file,obj):
    (D/file).write_text(json.dumps(obj,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
def leaves(path):
    """Both released STEP files store leaf definitions at vehicle coordinates."""
    doc=b.TDocStd_Document(b.TCollection_ExtendedString('MDTV-XCAF'))
    reader=STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(path)) != 1 or not reader.Transfer(doc):
        raise OSError(path)
    tool=b.XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    labels=OCP.TDF.TDF_LabelSequence()
    tool.GetShapes(labels)
    for i in range(1,labels.Length()+1):
        a=labels.Value(i)
        if tool.IsAssembly_s(a) or tool.IsReference_s(a):continue
        nm=b.TDataStd_Name()
        assert a.FindAttribute(b.TDataStd_Name.GetID_s(),nm)
        yield nm.Get().ToExtString(),tool.GetShape_s(a)
def broad(a,c,tol=0.00001):
    return all(min(a[k+3],c[k+3])-max(a[k],c[k])>tol for k in range(3))
def common(s,t):
    if not broad(bb(s),bb(t)):return 0.
    m=b.BRepAlgoAPI_Common(s,t)
    if not m.IsDone():raise ValueError('OCP boolean failed')
    return b.volume(m.Shape())
def distance(s,t):
    d=BRepExtrema_DistShapeShape(s,t)
    if not d.IsDone():raise ValueError('OCP distance failed')
    return round(d.Value(),5)
@dataclass
class Part:
    id:str
    group:str
    name:str
    shape:object
    grams:float
    basis:str
    color:str
    def record(self):
        return (self.group,self.name,self.shape,self.color)
    def replace(self,shape,name):
        return Part(self.id,self.group,name,shape,self.grams*vol(shape)/vol(self.shape),'原件质量按体积比修正',self.color)
def source():
    rows=original['rows'][:-1]
    assert len(rows)==167
    out=[]
    # XCAF groups by subassembly. Repeated names require a centroid match.
    from collections import defaultdict
    solids=defaultdict(list)
    for name,s in leaves(R1):
        pr=b.GProp_GProps()
        b.static(b.BRepGProp,"VolumeProperties",s,pr)
        solids[name].append((pr.CentreOfMass().Coord(),s))
    for i,r in enumerate(rows,1):
        n=r['part']
        choices=solids[n]
        if not choices:raise KeyError(n)
        j=min(range(len(choices)),key=lambda k:math.dist(r['center_mm'],choices[k][0]))
        center,s=choices.pop(j)
        out.append(Part(str(i),r['group'],n,s,r['mass_g'],r['basis'],b.GROUPS.get(r['group'],('', '#8595ad'))[1]))
    assert not any(solids.values())
    return out
if __name__=='__main__':
    for p in source():
        if int(p.id) in (*range(20,29),*range(37,45),*range(96,109),121):print(p.id,p.name,[round(k,2) for k in bb(p.shape)])
    for i,(n,s) in enumerate(leaves(MAG)):
        if i<5 or i>60:print(i,n,[round(k,2) for k in bb(s)])
