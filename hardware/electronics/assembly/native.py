"""Write the CAD solids for a new SolidWorks import without altering the baseline."""
from .build import HERE, OUT, SW
from pathlib import Path
import csv, json, shutil
from .reference import c
from OCP.STEPControl import STEPControl_Writer,STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone
from OCP.TopoDS import TopoDS_Compound
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.BRep import BRep_Builder
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps

D=SW.parents[1]/'tmp/sw_direct'
identity=[1.,0,0,0,1.,0,0,0,1.,0,0,0,1.,0,0,0]
def eachshape(sh):
 x=TopExp_Explorer(sh,TopAbs_SOLID)
 while x.More():
  yield x.Current()
  x.Next()
def measure(g):
 prop=GProp_GProps()
 BRepGProp.VolumeProperties_s(g,prop,1e-7)
 p=prop.CentreOfMass()
 return [p.X(),p.Y(),p.Z(),prop.Mass()]


def prepare(items,colors,updated):
    tmp=D/'step'
    tmp.mkdir(parents=True,exist_ok=True)
    parts={}
    folder=OUT/'建模'
    folder.mkdir(parents=True,exist_ok=True)
    for code,(asm,label,names) in updated.items():
        source=names if code in {'RB-WHB','RB-WHP','RB-BUCK','RB-CAN','RB-CANW','RB-CON'} else names[:1]
        poses=[identity]
        first=measure(items[names[0]])
        if len(names)>1 and len(source)==1:
            for k in names[1:]:
                if code=='RB-RA':
                    poses.append([-1.,0,0,0,1,0,0,0,-1.,-.020,0,.55,1.,0,0,0])
                    continue
                delta=[a-b for a,b in zip(measure(items[k]),first)]
                sample=c.move(items[names[0]],*delta[:3])
                assert abs(delta[3])<1e-4 and abs(c.common(sample,items[k])-c.vol(items[k]))<1e-4,(code,k,delta)
                tr=identity.copy()
                tr[9:12]=[round(v/1000,10) for v in delta[:3]]
                poses.append(tr)
        bb=TopoDS_Compound()
        builder=BRep_Builder()
        builder.MakeCompound(bb)
        bodies=[]
        for k in source:
            for g in eachshape(items[k]):
                builder.Add(bb,g)
                bodies.append(dict(n=k,c=colors[k],xyzv=measure(g)))
        assert bodies and all(r['xyzv'][3]>0 for r in bodies)
        name=code+'_'+label
        path=(OUT/asm/(name+'.SLDPRT')).relative_to(SW).as_posix()
        role='leads' if code in {'RB-WHB','RB-WHP','RB-CON'} else 'solid'
        q=dict(code=code,group=asm,desc=label,role=role,names=names,bodies=bodies,pose=poses,path=path)
        parts[code]=q
        w=STEPControl_Writer()
        assert w.Transfer(bb,STEPControl_AsIs)==IFSelect_RetDone
        assert w.Write(str(tmp/(code+'.step')))==IFSelect_RetDone
        shutil.copyfile(tmp/(code+'.step'),folder/(name+'.step'))
    (D/'parts.json').write_text(json.dumps(parts,indent=1,ensure_ascii=False),encoding='utf8')
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'装配清单.csv').open('w',newline='',encoding='utf-8-sig') as f:
        wr=csv.writer(f)
        wr.writerow(['子装配','变更件号','说明','数量','STEP 对应名'])
        for code,r in parts.items():
            wr.writerow([r['group'],code,r['desc'],len(r['pose']),' | '.join(r['names'])])
    print(len(parts),'files',sum(len(v['pose']) for v in parts.values()),'instances',flush=True)
