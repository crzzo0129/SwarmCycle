"""Local dimension links. Never reference neighbouring parts or a machine path."""
from __future__ import annotations
import re


def design_links(p):
    names = {v.split(" ",1)[1]:v for v in p.names}
    result = []
    def ref(s):
        # shorthand has a dimensional name followed by a sketch or a solid feature
        field, feature = s.split("@")
        return f'{field}@{names.get(feature,feature)}'
    def link(target, formula):
        full = ref(target)
        expr = re.sub(r'\[([^\]]+)\]',lambda m:'"'+ref(m.group(1))+'"',formula)
        result.append((full,expr))
    def same(target, source):
        link(target,"["+source+"]")
    if "车架安装法兰" in names:
        same("起面偏距@加厚根肩","法兰厚度@车架安装法兰")
        same("高度@截面_加厚根肩","高度@截面_车架安装法兰")
        link("切除深度@四孔安装组","[法兰厚度@车架安装法兰] + 1.5mm")
    if "圆头双耳毛坯" in names:
        link("肩端位置@截面_连杆与圆头叉耳","[法兰厚度@车架安装法兰] + [肩长@加厚根肩]")
        same("中心横距@截面_上下耳共轴销孔","铰点到法兰@截面_连杆与圆头叉耳")
        same("纵向位置3@截面_叉口与限位肩","纵向位置2@截面_叉口与限位肩")
        same("纵向位置4@截面_叉口与限位肩","纵向位置1@截面_叉口与限位肩")
        same("管脚中心距@路径_后叉下引弯道","中心横距@截面_出线管脚")
        link("下引终点@路径_后叉下引弯道","[起面偏距@出线管脚] + 1mm")
    if "中空梁主体" in names:
        link("起面偏距@中空梁主体","[法兰厚度@车架安装法兰] + [肩长@加厚根肩]")
        link("起面偏距@四面过渡肩","[起面偏距@中空梁主体] + [直梁长@中空梁主体]")
        face = "[起面偏距@四面过渡肩] + [拉伸长度@四面过渡肩]"
        link("起面偏距@分体连接板",face+" - [板厚@分体连接板]")
        link("分型面位置@路径_双圆弧相切过渡",face)
        link("切除深度@车架进线沉孔","[入口轴向位置@路径_双圆弧相切过渡] + [起面偏距@车架进线沉孔]")
    if "摆臂连接板" in names:
        same("孔径@截面_下叉耳摆动避让","孔径@截面_上叉耳摆动避让")
        same("切除深度@下叉耳摆动避让","切除深度@上叉耳摆动避让")
        link("起面偏距@下叉耳摆动避让","[起面偏距@上叉耳摆动避让] + [切除深度@上叉耳摆动避让]")
        link("高度@截面_铰接腹板","2 * [起面偏距@上叉耳摆动避让]")
        same("拉伸长度@摆轴圆台","高度@截面_铰接腹板")
        same("齿高@截面_转角限位齿","高度@截面_铰接腹板")
        link("拉伸长度@铰接腹板","[起面偏距@摆臂连接板] + [板厚@摆臂连接板]")
    if "分体螺钉双通孔" in names:
        plate = "分体连接板" if "分体连接板" in names else "摆臂连接板"
        face = f"[起面偏距@{plate}] + [板厚@{plate}]"
        link("起面偏距@防呆定位凹口",face+" - [切除深度@防呆定位凹口] + 0.15mm")
        link("起面偏距@磁铁螺钉头避空",face+" - [切除深度@磁铁螺钉头避空] + 0.2mm")
        link("起面偏距@分体螺钉双通孔",f"[起面偏距@{plate}] - 1mm")
        link("切除深度@分体螺钉双通孔",f"[板厚@{plate}] + 2mm")
    if "磁铁根部引线孔" in names:
        same("起面偏距@防呆定位凸台","拉伸长度@防呆定位凸台")
        same("孔径@截面_装线槽圆顶","线孔直径@磁铁根部引线孔")
        same("槽净宽@装线槽阶梯底","线孔直径@磁铁根部引线孔")
        if "后引弯管加强" in names:
            end = "18.5mm + [磁座转弯半径@路径_磁座转向与下引]"
        else:
            end = ("[线根位置@路径_磁铁出线圆弧] + [引出直段@路径_磁铁出线圆弧]"
                   " + [出线弯曲半径@路径_磁铁出线圆弧]")
        link("中心横距@截面_装线槽圆顶",f"({end}) / 1.414213562373095")
        same("中心纵距@截面_装线槽圆顶","中心横距@截面_装线槽圆顶")
        link("圆顶轴距@截面_装线槽阶梯底",end)
        link("留唇半径@截面_装线槽阶梯底","[圆顶轴距@截面_装线槽阶梯底] - [孔径@截面_装线槽圆顶] / 2")
    return result


def apply(p):
    links = design_links(p)
    if not links:
        return 0
    m = p.doc.GetEquationMgr
    expected = {}
    for key,expr in links:
        d = p.doc.Parameter(key)
        if d is None:
            raise RuntimeError("Missing parameter " + key)
        expected[key] = d.SystemValue
        k = m.Add2(-1,f'"{key}" = {expr}',True)
        if k<0:
            raise RuntimeError(f"Failed equation {key} = {expr}")
    m.EvaluateAll
    if not p.doc.ForceRebuild3(False):
        raise RuntimeError("Rebuild after dimension links")
    for key,value in expected.items():
        actual = p.doc.Parameter(key).SystemValue
        if abs(actual-value)>1.e-8:
            raise RuntimeError(f"{key} {actual:.7f} != {value:.7f}")
    return len(links)
