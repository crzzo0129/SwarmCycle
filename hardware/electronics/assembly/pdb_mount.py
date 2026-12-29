"""Use the four PDB mounting holes and four captive inserts in the printed rim."""
from . import fittings as f
from .reference import frame, route_data, rounded

TABS, AXES = frame.TABS, frame.AXES
c,b=f.c,f.b

def lead(y=-64.15,z=237.6):
    return rounded([(-12,-64,257),(-49,-64,257),(-49,-65,217),(-27,-65,217),
        (-6,y,z),(16,y,z),(36,-65,232.5),(78,-65,232.5),(78,-40.5,232.5)],
        [16,16,12,12,16,16,11]).solid(2.2)

def rerouted():
    # Leave the PDB connectors and bend radii alone. Offset the two transverse
    # runs either side of the moving leads, including the loose end of A.
    spec=route_data.routes()
    result={}
    for name,indices,z in [('MKS feed',(1,2),244.5),('Battery A',(4,5,6),232.25)]:
        points,radii,radius=spec[name]
        points=[list(v) for v in points]
        for i in indices:
            points[i][2]=z
        result[name]=rounded(points,radii).solid(radius)
    return result

def build(items):
    remove={f.RIM,'PDB tapped carrier','PDB dielectric 0.2','Battery B','Battery A','MKS feed'} | {
        k for k in items if k.startswith(('PDB carrier M2x5','PDB board M2x4'))}
    assert remove<=items.keys() and len(remove)==14,remove-items.keys()
    rim=items[f.RIM]
    for x,z in TABS:
        rim=c.fuse(rim,c.cyl((x,-77,z),b.Y,2.18,3.5))
    rim=c.fuse(rim,c.box(13,-76.9,232,6,5.4,13))
    new={f.RIM:rim,'Battery B':lead(),**rerouted()}
    seats={}
    for i,(x,z) in enumerate(AXES,1):
        new[f.RIM]=c.fuse(new[f.RIM],c.cyl((x,-76.9,z),b.Y,3.5,5.4))
        new[f.RIM]=f.socket(new,seats,f.RIM,(0,-1,0),'mjpower-ss r2',
            f'PDB board M2x5 {i}',f'PDB insert M2 {i}',(x,-69.4,z),2.1,2,5)
    new[f.RIM]=f.clean(new[f.RIM])
    kept={k:g for k,g in items.items() if k not in remove}
    checks={'clashes':f.layout.clashes(new)+f.layout.clashes(new,kept),
            'lead_to_bolt':min(c.distance(new['Battery B'],new[k]) for k in seats),
            'lead_to_A':c.distance(new['Battery B'],new['Battery A']),
            'A_to_rim':c.distance(new['Battery A'],new[f.RIM]),
            'MKS_XT30':c.distance(new['MKS feed'],kept['XT30 MKS feed']),
            'XT90_A':c.distance(new['Battery A'],kept['XT90']),
            'XT90_B':c.distance(new['Battery B'],kept['XT90']),
            'MKS_z':244.5, 'A_z':232.25,
            'x_z':AXES,'engagement':2.5}
    assert not checks['clashes'] and all(f.valid(g) for g in new.values()),checks
    assert max(checks[k] for k in ('XT90_A','XT90_B','MKS_XT30'))<1e-4,checks
    return remove,new,checks
