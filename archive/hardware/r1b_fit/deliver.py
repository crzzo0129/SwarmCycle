"""Build STEP, previews, inertia budgets, trial STLs and docking regression."""
from assembly import *
from battery.verify import printable, validity
from wheel.mesh import wheel_mesh
from itertools import combinations
import argparse
import re

def aggregate(rows):
    m=sum(i[0] for i in rows)
    c=sum(i[0]*i[1] for i in rows)/m
    I=sum(im+g*((r-c)@(r-c)*np.eye(3)-np.outer(r-c,r-c)) for g,r,im in rows)*1e-9
    assert min(np.linalg.eigvalsh(I))>0
    return dict(mass_g=m,center_mm=c.tolist(),I_com_kg_m2=I.tolist())
def estimate(ps):
    body=[]
    rows=[]
    subsets={'support':[],'shell':[]}
    for q in ps:
        pr=b.GProp_GProps()
        b.static(b.BRepGProp,'VolumeProperties',q.shape,pr)
        m=q.grams
        mat=pr.MatrixOfInertia()
        r=np.array(pr.CentreOfMass().Coord())
        I=np.array([[mat.Value(i+1,j+1) for j in range(3)] for i in range(3)])*(m/pr.Mass())
        body.append((m,r,I))
        rows.append(dict(id=q.id,part=q.name,mass_g=m,center_mm=r.tolist(),basis=q.basis))
        if q.id.isdigit():
            material=original['rows'][int(q.id)-1]['basis']
            if 'PETG' in material:
                subsets['support' if '85%' in material else 'shell'].append(body[-1])
    budget=original['rows'][-1]
    body.append((budget['mass_g'],np.array(budget['center_mm']),np.zeros((3,3))))
    result=aggregate(body)
    result['print_mass']=dict(density_g_cm3=1.27,support_solid_fraction=.85,**{k:aggregate(v) for k,v in subsets.items()})
    result['rows']=rows+[budget]
    return result

def dock_check(ps):
    # A containing cylinder excludes all non-neighbouring pairs before booleans.
    # The radius of a rotated bounding box is conservative about the rear pivot.
    pivot=(old.PIVOT_X,0,0)
    def fixed_box(s,dx,dy,yaw):
        a=bb(s)
        xs=[];ys=[]
        c,t=math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
        for x in (a[0],a[3]):
            for y in (a[1],a[4]):
                xs.append(dx+pivot[0]+(x-pivot[0])*c-y*t)
                ys.append(dy+(x-pivot[0])*t+y*c)
        return (min(xs),min(ys),a[2],max(xs),max(ys),a[5])
    def check(left,right,dx,dy,yaw):
        hits=[]
        for k,s in right:
            lim=fixed_box(s,dx,dy,yaw)
            m=None
            for h,t in left:
                if not broad(bb(t),lim):continue
                if m is None:m=move(s,x=dx,y=dy,yaw=yaw,pivot=pivot)
                v=common(m,t)
                if v>1e-5:hits.append([h,k,round(v,6)])
        return hits
    allp=[(p.id,p.shape) for p in ps]
    static=[(p.id,p.shape) for p in ps if p.group!='rearHead']
    head=[(p.id,p.shape) for p in ps if p.group=='rearHead']
    assert head
    d={}
    for a in range(-30,31,5):
        d['head_'+str(a)]=check(static,head,0,0,a)
        if a in (-30,0,30):
            turned=static+[(k,move(s,yaw=a,pivot=pivot)) for k,s in head]
            d['coupled_'+str(a)]=check(turned,allp,-320*math.cos(math.radians(a)),-320*math.sin(math.radians(a)),a)
    for s in (0,15,-15):
        d['side_'+str(s)]=check(allp,allp,s,320+(.5 if s else 0),0)
    return d

def viewer(ps,m):
    template=(HW/'scripts/magnetic_flat/viewer.html.in').read_text(encoding='utf8')
    lib=HW/'scripts/viewer_lib'
    js='/*\n'+(lib/'three-LICENSE.txt').read_text(encoding='utf8')+'\n*/\n'+(lib/'three.min.js').read_text(encoding='utf8')
    js+='\n'+(D/'wheel/surface.js').read_text(encoding='utf8')
    profile=WHEEL_FIT.profile()
    ground_z=b.WHEEL_Z-profile.diameter/2
    data=dict(groups={k:dict(title=n,color=c,explode=e) for k,(n,c,e) in b.GROUPS.items() if any(p.group==k for p in ps)},
        parts=[dict(group=p.group,name=p.id+'  '+p.name,color=p.color,
                    **(wheel_mesh(b,p.shape) if p.id=='W0' else b.mesh(p.shape))) for p in ps],
        bounds=bb(b.compound([p.shape for p in ps])),wheelCenterDistance=round(b.WHEEL_C,2),
        beltWidth=9,groundZ=ground_z,wheelZ=b.WHEEL_Z,tire=profile.summary(),
        flywheel=b.flywheel_dimensions(),baselineMass={'center_mm':original['center_mm']},
        mass={k:v for k,v in m.items() if k!='rows'},battery=next(r for r in m['rows'] if r.get('id')=='98'),
        cargo=dict(clear=[170,116,34],floor=400),dock=dict(pivot=[old.PIVOT_X,0,295],yawLimit=30,faceOffset=160,overhang=20,diameter=34,depth=18))
    template=re.sub('  <a href="../bom/.*?</header>', '''  <a href="wheel/crown.html">圆冠与接地</a>
  <a href="inventory.html">订单与缺口</a>
  <a href="README.md">试装记录</a></header>''',template,flags=re.S)
    for before,after in [
        ('齐平顶四向磁吸版','首样试装版 / Ø152 圆冠'),('SwarmCycle_R1B_magnetic_flat.step','R1B_fit.step'),
        ('SteadyWin DD9015-1 · MAD M6C12 EEE 150KV','已购件适配　/　橙红色为线束与接头量规　/　仅供断电试装'),
        ('拱顶与储物','上舱检修空间'),('储物通行净尺寸（mm）','空余通道检查（mm）'),('对应净容积','检查体积'),
        ('半球底径 × 高度','顶面离地（未压缩）'),("'Ø'+2*cad.cargo.roofRadius+' × '+cad.cargo.roofRadius+' mm'","'386 mm'"),
        ('正值朝车头。货物以 60 mm 高的方箱示意，质量输入用于估算质心。','上舱用于电控，禁止堆货。顶面方块仅供静态质心试算。'),
        ('value="225"','value="208"'),('被动滚动轮','圆冠蜂窝轮'),('Ø175 × 50 · 外形占位',f'Ø{profile.diameter:g} × {profile.width:g} · R{profile.crown_radius:g} 估计'),
        ('Ø12 × 130','Ø12 × 130 待核'),('内部储物空间','上舱电控布置'),('grid.position.z=-.45','grid.position.z=cad.groundZ-.45'),
        ('滚动轮为原型占位。','主轮轴孔和传扭面待测。'),("['frame','electronics','cover']","['frame','electronics','cover','mag4','rack','route','drawer','body','door','roof']"),
        ('const material=new THREE.MeshStandardMaterial({color:part.color', 'const material=part.tireVertices?wheelMaterial(geo,part,cad.tire,cad.wheelZ):new THREE.MeshStandardMaterial({color:part.color'),
        ('<button id="fit">复位</button>','<button id="tire">轮胎特写</button><button id="electronics">电控特写</button><button id="slide">抽出电池</button><button id="fit">复位</button>'),
        ('重量和位置按静态力矩计算。','质心对应装回抽屉、无爆炸偏移、后磁头居中时的整机。'),
        ('function updatePartTransforms(){','''function updatePartTransforms(){
  for(const o of objects) if(/^L[01] /.test(o.userData.name))o.visible=true;
  markers.visible=document.querySelector('#mass-visible').checked && document.querySelector('#tire').getAttribute('aria-pressed')!=='true';
  document.querySelector('#slide').setAttribute('aria-pressed','false');'''),
        ("document.querySelector('#fit').onclick=()=>setView('iso');",'''function reset(){
  document.querySelector('#tire').setAttribute('aria-pressed','false');
  for(const check of Object.values(visibility)){check.checked=true;check.dispatchEvent(new Event('change'));}
  pick(null);
  for(const o of objects)o.visible=true;
  explosion.value=0;yaw.value=0;updatePartTransforms();
  document.querySelector('#inspect').setAttribute('aria-pressed','false');setView('iso');
}
document.querySelector('#fit').onclick=reset;
document.querySelector('#tire').onclick=()=>{
  const selectedBefore=document.querySelector('#tire').getAttribute('aria-pressed')==='true';
  reset();
  if(selectedBefore)return;
  document.querySelector('#tire').setAttribute('aria-pressed','true');
  for(const [key,check] of Object.entries(visibility)) if(key!=='wheel'){
    check.checked=false;check.dispatchEvent(new Event('change'));
  }
  selected.textContent='Ø'+cad.tire.diameter_mm+' × '+cad.tire.width_mm+' 圆冠蜂窝轮';
  details.textContent='试配主冠 R'+cad.tire.crown_radius_mm+'，胎肩 R'+cad.tire.shoulder_radius_mm+'。胎纹仅作示意。点上方「圆冠与接地」检查侧倾。';
  markers.visible=false;
  target.set(0,0,cad.wheelZ+5);span=108;az=-.82;el=.22;render();
};
document.querySelector('#electronics').onclick=()=>{
  reset();
  for(const key of ['roof','door','frame','dock','rearHead','cover','fly','flyDrive']){
    visibility[key].checked=false;visibility[key].dispatchEvent(new Event('change'));
  }
  target.set(0,17,282);span=113;az=-1.29;el=.59;render();
};
document.querySelector('#slide').onclick=()=>{
  reset();for(const o of objects) if(/^L[01] /.test(o.userData.name))o.visible=false;
  groupObjects.drawer.position.x=135;markers.visible=false;
  document.querySelector('#slide').setAttribute('aria-pressed','true');
  selected.textContent='电池抽屉向前移出 135 mm';
  details.textContent='断电、拔线、拆两颗前螺钉后直抽。图中仅展示刚性件，未模拟引线弯折。';
  target.set(72,0,245);span=188;az=1.12;el=.18;render();
};'''),
        ('objects.filter(o=>o.parent.visible)','objects.filter(o=>o.visible&&o.parent.visible)')]:
        if before not in template:raise KeyError(before)
        template=template.replace(before,after)
    html=template.replace('/* THREE_BUNDLE */',js).replace('/* CAD_DATA */',json.dumps(data,ensure_ascii=False,separators=(',',':')))
    (D/'index.html').write_text(html,encoding='utf8')

def deliver():
    src=source()
    ps=prepare(src)
    p={q.id:q.shape for q in ps}
    m=estimate(ps)
    before=estimate(src)
    assert abs(before['mass_g']-original['mass_g'])<.01
    save('mass.json',dict(before={k:v for k,v in before.items() if k!='rows'},after=m,
        ground_z_mm=[2.5,b.WHEEL_Z-WHEEL_FIT.diameter/2],model='uniform density by part, zero-mass fit gauges, 65 g lumped fasteners'))
    print('mass',m['mass_g'],m['center_mm'],flush=True)
    if '--view-only' in sys.argv:
        viewer(ps,m)
        return
    details={}
    for name,shape in [('M5_relief',p['28']),('service_floor',p['121'])]:
        details[name]=validity(shape)
        single=D/(name+'.step')
        b.write_step(single,name,shape)
        saved=b.read_step(single)
        delta=vol(saved)-vol(shape)
        if validity(saved)['solids']!=1 or abs(delta)>0.001:raise ValueError(single)
        details[name]['step_volume_delta_mm3']=delta
        details[name].update(printable(D/(name+'.stl'),move(shape,rot_x=90) if name=='M5_relief' else shape))
        print(name,details[name],flush=True)
    total=b.compound([q.shape for q in ps])
    fn=D/'R1B_fit.step'
    b.write_step(fn,'R1B fit study / crowned 152 / MAG4 / MKS',total,[q.record() for q in ps])
    reread=list(leaves(fn))
    assert len(reread)==len(ps)
    details['STEP']={'leaves':len(reread),'volume_delta_mm3':vol(b.read_step(fn))-vol(total),
         'sum_individual_volume_delta_mm3':sum(vol(s) for _,s in reread)-sum(vol(p.shape) for p in ps),
         'invalid_after_import':[n for n,s in reread if not b.BRepCheck_Analyzer(s).IsValid()]}
    print('STEP', details['STEP'],flush=True)
    viewer(ps,m)
    print('viewer ready',flush=True)
    details['docking']=dock_check(ps)
    save('export_checks.json',details)
    print('dock',details['docking'],flush=True)
if __name__=='__main__':deliver()
