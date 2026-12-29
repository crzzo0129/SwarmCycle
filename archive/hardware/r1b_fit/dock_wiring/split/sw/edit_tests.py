"""Extra in-memory edits of functional interfaces. Never save any trial dimension."""
from __future__ import annotations
import hashlib
import json
from . import audit,catalog

# Key, edited dimension, entered value and expected follower dimensions (mm).
TRIALS = {
    "MF-056B":[
        ("铰点到法兰@截面_连杆与圆头叉耳",38.1,{"中心横距@截面_上下耳共轴销孔":38.1}),
        ("中心横距@截面_出线管脚",16.1,{"管脚中心距@路径_后叉下引弯道":16.1})],
    "MF-057A":[
        ("起面偏距@02 上叉耳摆动避让",6.45,{"拉伸长度@06 摆轴圆台":12.9,
        "高度@截面_铰接腹板":12.9,"齿高@截面_转角限位齿":12.9})],
    "MF-055A":[
        ("分体端弯曲半径@路径_双圆弧相切过渡",5.55,{}),
        ("板厚@06 分体连接板",6.1,{"起面偏距@06 分体连接板":43.4,
         "切除深度@12 分体螺钉双通孔":8.1})],
    "MF-054A":[
        ("分体端弯曲半径@路径_双圆弧相切过渡",5.55,{})],
    "MF-057B":[
        ("线孔直径@11 磁铁根部引线孔",4.7,{"槽净宽@13 装线槽阶梯底":4.7,
         "孔径@截面_装线槽圆顶":4.7,"留唇半径@截面_装线槽阶梯底":22.65})],
    "MF-054B":[
        ("出线弯曲半径@路径_磁铁出线圆弧",5.55,{"圆顶轴距@截面_装线槽阶梯底":23.55})],
    "MF-055B":[
        ("出线弯曲半径@路径_磁铁出线圆弧",5.55,{"圆顶轴距@截面_装线槽阶梯底":23.55})],
    "MF-059B":[("槽宽@截面_挡圈槽刀口",1.15,{})],
    "J3-U":[("回环半径@路径_活动U弯",13.5,{})],
    "REF-PCB":[("孔列间距@09 双排针二十列",2.52,{})]
}


def gpio_pitch(doc, name, requested):
    """This edit moves existing holes. It should change pitch, not board volume."""
    dim = doc.Parameter(name)
    old = dim.SystemValue*1000.
    assert dim.SetSystemValue3(requested/1000.,1,None)==0
    vol = audit.rebuild(doc,1)
    holes = []
    for f in doc.GetBodies2(0,False)[0].GetFaces():
        s = f.GetSurface
        if s.Identity==4002:
            params = s.CylinderParams
            if abs(params[-1]-.0005)<1.e-8:
                holes.append((round(params[0]*1000,5),round(params[2]*1000,5)))
    cols = sorted({x for x,z in holes})
    assert len(holes)==40 and len(cols)==20
    assert all(abs(b-a-requested)<1.e-5 for a,b in zip(cols,cols[1:])), cols
    return dict(name=name,from_mm=old,to_mm=requested,edited_mm3=round(vol,6),x_mm=cols)


def functional(sw,out,scratch):
    specs = {s.key:s for s in catalog.catalogue()}
    results=[]
    for key,tests in TRIALS.items():
        spec = specs[key]
        file = out/spec.path
        original = hashlib.sha256(file.read_bytes()).hexdigest()
        doc,warning = audit.open_doc(sw,file)
        try:
            assert not warning
            for dim,requested,followers in tests:
                first = doc.Parameter(dim)
                old = first.SystemValue*1000.
                if key=="REF-PCB":
                    row = gpio_pitch(doc,dim,requested)
                else:
                    row = audit.trial(doc,spec,dim,requested-old)
                for k,expected in followers.items():
                    actual = 1000.*doc.Parameter(k).SystemValue
                    if abs(actual-expected)>1.e-5:
                        raise RuntimeError((key,dim,k,actual,expected))
                if first.SetSystemValue3(old/1000.,1,None)!=0:
                    raise RuntimeError(dim)
                audit.rebuild(doc,spec.bodies)
                results.append(dict(key=key,followers=followers,**row))
                print("EDIT",key,dim,len(followers),flush=True)
        finally:
            sw.CloseDoc(doc.GetTitle)
        assert hashlib.sha256(file.read_bytes()).hexdigest()==original
    (scratch/"edited.json").write_text(json.dumps(results,ensure_ascii=False,indent=2),encoding="utf8")
    return results

