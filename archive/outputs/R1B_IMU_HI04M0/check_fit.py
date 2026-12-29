"""SwarmCycle R1B / EVAL HI04M0-MI0 optional upper bracket. Dimensions in mm.
Run from the project root with the existing OCP environment. No in-place CAD edits.
Pass the manufacturer's original "EVAL HI04XX.STEP" file as argument 1.
Source: https://www.hipnuc.com/static/file/hi04/HI04_CAD_CAE.zip
"""
import sys, math, hashlib, json
from pathlib import Path
sys.path.insert(0,str(Path.cwd()))
from hardware.r1b_fit import core as c
from hardware.r1b_fit.battery.verify import printable
from hardware.r1b_fit.dock_wiring import export
from hardware.electronics.r1b_layout.secured.direct import build, battery, fittings as f
from hardware.electronics.r1b_layout.ring15.check import clean, valid
from hardware.electronics.r1b_layout import layout
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_SOLID, TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.TopoDS import TopoDS
from OCP.GeomAbs import GeomAbs_Cylinder
b = c.b
Z = b.Z
OUT = Path('outputs/R1B_IMU_HI04M0')
DATUM = 308.0
TOP = 314.2
MOUNTS = [(52.5,-14.5),(52.5,14.5)]
HOLES = [(42.5,0),(66.5,-10),(66.5,10)]
SCREW_SEAT = TOP+1.62
def shapes(g,t=TopAbs_SOLID):
    it=TopExp_Explorer(g,t)
    while it.More():
        yield it.Current()
        it.Next()
def bounds(g):
    return [round(x,5) for x in c.bb(g)]
def read_board(src):
    r=STEPControl_Reader()
    assert r.ReadFile(str(src))==1
    r.TransferRoots()
    ev=r.OneShape()
    low,left,z,high,right,tip=c.bb(ev)
    tr=b.gp_Trsf()
    tr.SetRotation(b.gp_Ax1(b.gp_Pnt(0,0,0),b.gp_Dir(0,1,0)),math.pi)
    ev=c.move(b.BRepBuilderAPI_Transform(ev,tr,True).Shape(),
              51.5+(low+high)/2,-(left+right)/2,TOP+tip)
    assert bounds(ev)==[34.5,-12.,314.2,68.5,12.,320.51],bounds(ev)
    pp=list(shapes(ev))
    assert len(pp)==5
    axes=set()
    for face in shapes(pp[0],TopAbs_FACE):
        fa=BRepAdaptor_Surface(b.static(TopoDS,'Face',face))
        if fa.GetType()==GeomAbs_Cylinder and abs(fa.Cylinder().Radius()-1.1)<.001:
            axes.add(tuple(round(w,4) for w in fa.Cylinder().Location().Coord()[:2]))
    assert axes==set(HOLES),axes
    assert all(valid(s) for s in pp)
    # Bake the supplier's instance placements into each leaf. Project STEP
    # consumers read leaf definitions in vehicle coordinates without transforms.
    pp=[b.BRepBuilderAPI_Transform(g.Located(b.TopLoc_Location()),
                                  g.Location().Transformation(),True).Shape() for g in pp]
    assert all(g.Location().IsIdentity() and valid(g) for g in pp)
    assert bounds(b.compound(pp))==bounds(ev)
    return b.compound(pp),pp
def hexsolid(x,y,z,af,h):
    rad=af/math.sqrt(3)
    return b.prism([(x+rad*math.cos(k*math.pi/3),y+rad*math.sin(k*math.pi/3),z)
                    for k in range(6)],(0,0,h))
def bracket(printable_pilots):
    half=[(38.5,-4.5),(47.5,-13.5),(48.5,-18.5),(56.5,-18.5),
          (58.5,-14),(68.5,-14),(70.5,-12)]
    outline=half+[(x,-y) for x,y in reversed(half)]
    plate=b.prism([(x,y,DATUM) for x,y in outline],(0,0,5.2))
    for x,y in MOUNTS:
        # Print bore for a trial insert, versus installed clearance envelope.
        plate=c.cut(plate,c.cyl((x,y,307.9),Z,1.75 if printable_pilots else 1.9,4.1),
                    c.cyl((x,y,311.9),Z,1.45,1.7))
    for x,y in HOLES:
        plate=c.fuse(plate,c.cyl((x,y,313.2),Z,2.05,1.0))
        plate=c.cut(plate,hexsolid(x,y,307.9,3.50,2.50),
                    c.cyl((x,y,310.3),Z,1.10,4.1))
    plate=clean(plate)
    assert valid(plate) and bounds(plate)==[38.5,-18.5,308.,70.5,18.5,314.2]
    return plate
def small_screw(x,y):
    seat=SCREW_SEAT+.30
    screw=c.fuse(c.cyl((x,y,seat-8),Z,.80,8),c.cyl((x,y,seat),Z,1.5,1.60))
    return c.cut(screw,hexsolid(x,y,seat+.78,1.50,1.1))
def hardware():
    bits={}
    for i,(x,y) in enumerate(MOUNTS,1):
        bits[f'Frame bolt {i} M2.5x10']=f.cap((x,y,302),Z,2.5,10)
        bits[f'Frame insert {i} M2.5']=b.ring((x,y,308),Z,1.90,1.25,4)
    for i,(x,y) in enumerate(HOLES,1):
        bits[f'PCB bolt {i} M1.6x8']=small_screw(x,y)
        bits[f'PCB washer {i}']=b.ring((x,y,SCREW_SEAT),Z,1.75,.90,.30)
        bits[f'PCB nut {i} M1.6']=c.cut(hexsolid(x,y,309.1,3.2,1.3),
                                           c.cyl((x,y,309),Z,.8,1.6))
    assert all(valid(g) for g in bits.values())
    return bits

def evaluate_usb(fixed,added,sweeps):
    """Trial shape envelopes, not a claim about any off-the-shelf cable."""
    from hardware.r1b_fit.dock_wiring.split.harness import rounded
    # Pi connector positions inferred from the existing outer CAN plug, the
    # port pitch and the board drawing. Confirm the inner socket on hardware.
    elbow=c.box(45.5,29.25,266.4,13,8,15)
    straight=c.box(45.5,29.25,266.4,20,8,15)
    u=rounded([(56,33.25,281.4),(56,33.25,287.4),(64,33.25,297.4),
               (64,33.25,316),(51,33.25,316)],[8,8,10])
    v=rounded([(-6,33.25,316),(-18,33.25,316),(-18,-6,318),(22.5,-6,318)],[10,10])
    test={'USB-A side exit':elbow,'Riser D4':u.solid(2),
          'In-line adapter allowance':c.box(-6,24.25,310.5,57,18,11),
          'Return D4':v.solid(2),'J1 plug allowance':c.box(22.5,-12,314.5,12,12,7)}
    hits=layout.clashes(test,fixed|added)+layout.clashes(test)+layout.clashes(test,sweeps)
    blocked=layout.clashes({'Straight USB sample':straight},fixed)
    assert not hits and any(row[1]=='CANable USB' for row in blocked),(hits,blocked)
    gap=min(c.distance(elbow,g) for g in sweeps.values())
    assert abs(gap-.60)<.0001
    return dict(assumption='Plug and cable gauges only, not measured accessories. Excludes excess length.',
                inserted_plug_outside_mm=[13,8,15],elbow_mm=bounds(elbow),coupler_mm=bounds(test['In-line adapter allowance']),
                body_to_drawer_with_play_mm=gap,body_to_canable_lead_mm=c.distance(elbow,fixed['CANable USB']),
                sample_route_length_mm=[round(u.length,2),round(v.length,2)],sample_diameter_mm=4,
                clashes_mm3=hits,straight_plug_20x8x15_conflicts_mm3=blocked)

def verify(installed,board,parts,plate,bits):
    fixed={k:v for k,v in installed.items() if not k.startswith('IMU ')}
    assert len(installed)==351 and len(fixed)==344
    assert bounds(installed['IMU reserve'])==[46.5,-11.,291.,58.5,11.,300.]
    assert [bounds(installed[f'IMU insert M2.5 {y}'])[:2] for _,y in MOUNTS]==[[50.6,-16.4],[50.6,12.6]]
    added={'HI04 EVAL':board,'Upper plate':plate,**bits}
    # This gauge is a reservation for the plug and the start of the lead.
    # It does not represent the rest of the supplied 1 metre lead.
    plug=c.box(4.5,-13,314,30,14,8)
    worst=c.box(34.35,-12.15,314.2,34.30,24.30,6.5)
    inner=layout.clashes(added)
    body=layout.clashes(added,fixed)
    plugcheck=layout.clashes({'Plug clearance':plug},added|fixed)
    maxcheck=layout.clashes({'Maximum PCB body':worst},fixed|{'plate':plate})
    assert not (inner or body or plugcheck or maxcheck),(inner,body,plugcheck,maxcheck)
    assert c.distance(board,plate)==0 and c.distance(plate,fixed[f.RIM])==0
    # Each standoff and each screw/washer/insert must be bearing on its seat.
    for i,(x,y) in enumerate(HOLES,1):
        assert c.distance(c.cyl((x,y,313.2),Z,2.05,1.),board)==0
        washer=bits[f'PCB washer {i}']
        assert c.distance(washer,board)==0
        assert c.distance(washer,bits[f'PCB bolt {i} M1.6x8'])==0
        assert c.distance(bits[f'PCB nut {i} M1.6'],plate)==0
    for i,(x,y) in enumerate(MOUNTS,1):
        assert c.distance(bits[f'Frame bolt {i} M2.5x10'],fixed[f.RIM])==0
        assert c.distance(bits[f'Frame insert {i} M2.5'],plate)==0
    # Retain the project's continuous tray and cable gauges, including play.
    pack={k:installed[k] for k in battery.LOAD}
    boxes=battery.measured.slabs(pack)
    del boxes['Tray']
    sweeps=battery.sweep({'Tray':battery.STOCK},-.25,135,.4)
    sweeps.update(battery.sweep(boxes,-.25,135,.4,True))
    travel=layout.clashes(added|{'Plug':plug},sweeps)
    assert not travel,travel
    upper={f'top key {i}':c.cyl((x,y,317.72),Z,1.65,24)
            for i,(x,y) in enumerate(HOLES)}
    lower={f'under key {i}':c.cyl((x,y,239.5),Z,2.5,60)
            for i,(x,y) in enumerate(MOUNTS)}
    top=layout.clashes(upper,added|{k:v for k,v in fixed.items() if k!='MF-047'})
    low=layout.clashes(lower,added|{k:v for k,v in fixed.items()
                      if k not in battery.LOAD|{battery.TRAY}})
    with_pack=layout.clashes(lower,fixed)
    assert not top and not low and with_pack,(top,low,with_pack)
    lid=fixed['MF-047']
    gaps={'nominal_board_to_lid':c.distance(board,lid),
          'max_height_board_to_lid':c.distance(worst,lid),
          'plug_gauge_to_lid':c.distance(plug,lid)}
    assert gaps==dict(nominal_board_to_lid=2.49,max_height_board_to_lid=2.30,plug_gauge_to_lid=1)
    report=dict(input_objects=len(installed),retained_objects=len(fixed),
        usb_test=evaluate_usb(fixed,added,sweeps),
        removed=[k for k in installed if k not in fixed],plate_mm=bounds(plate),
        board_mm=bounds(board),hardware_count=len(bits),mount_xy_mm=MOUNTS,
        pcb_xy_mm=HOLES,manufacturer_board_step_hole_mm=2.2,manual_hole_mm=[1.9,2.1],
        old_reservation_mm=bounds(installed['IMU reserve']),gaps_mm=gaps,
        tested_plug_envelope_mm=bounds(plug),tray_stroke_mm=[-.25,135],tray_play_yz_mm=.4,
        clashes_mm3={'inside':inner,'cabin':body,'local_plug':plugcheck,
            'max_board_external':maxcheck,'tray_and_pack_sweep':travel,
            'upper_tool_without_lid':top,'lower_tool_without_tray_and_pack':low},
        tool_clashes_with_loaded_tray_mm3=with_pack,
        notes=['Geometric checks only. Remove the lid and loaded tray for access.',
               'Actual wiring, manufacturing tolerances, strength and live performance remain unverified.',
               'Clear the nominal mounting holes on the printed bracket only. Do not drill the PCB.'])
    return report

def export_fit(src,installed,parts,plate,bits,trial,report):
    OUT.mkdir(parents=True,exist_ok=True)
    report['input_sha256']={src.name:build.sha(src),build.STEP.name:build.sha(build.STEP)}
    assert report['input_sha256'][build.STEP.name]==json.loads(
        build.STEP.with_name('check.json').read_text('utf8'))['sha256']
    report['print']=printable(OUT/'R1B-HI04-trial.stl',trial)
    report['print']['solid_volume_mm3']=round(c.vol(trial),3)
    report['print']['size_mm']=[32,37,6.2]
    assert abs(c.vol(trial)-c.vol(plate)-2*math.pi*(1.90**2-1.75**2)*4)<1e-4
    b.write_step(OUT/'R1B-HI04-trial.step','R1B HI04 upper bracket - print pilot',trial)
    # Include only the nearby crossbar in the preview, to show the bolt directions.
    source=installed[f.RIM]
    cutter=c.box(30,-24,298,46,48,14)
    cross=b.BRepAlgoAPI_Common(source,cutter).Shape()
    assert valid(cross)
    export.COL.update(plate='287997',board='197859',chip='ADB8BD',conn='FADE99',
                      metal='788CA0',washer='DEF1ED',frame='B7C6D0')
    tree={'Reference only - clipped beam':[('R1B front crossbar - cutaway',cross,'frame')],
          'Installed bracket - insert OD':[('R1B HI04 carrier after insertion',plate,'plate')],
          'Hardware':[(k,v,'washer' if 'washer' in k else 'bush' if ('nut' in k or 'insert' in k)
                      else 'metal') for k,v in bits.items()],
          'Manufacturer EVAL HI04XX':[(key,g,color) for key,g,color in zip(
                     ['PCB','Cap','HI04 module','J1 - UART','J2'],parts,
                     ['board','chip','board','conn','conn'])]}
    report['assembly_roundtrip']=export.write(OUT/'R1B-HI04-fit.step',tree,purpose='Local fit only')
    (OUT/'fit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    print('Verified:',report['gaps_mm'],report['print'],report['assembly_roundtrip'],flush=True)

if __name__=='__main__':
    src=Path(sys.argv[1])
    board,parts=read_board(src)
    plate=bracket(False)
    trial=bracket(True)
    bits=hardware()
    installed=dict(c.leaves(build.STEP))
    print('Read STEP:',len(installed),'objects',flush=True)
    report=verify(installed,board,parts,plate,bits)
    print('Clearances checked',report['gaps_mm'],flush=True)
    export_fit(src,installed,parts,plate,bits,trial,report)
