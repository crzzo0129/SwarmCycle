"""CAD mesh for the fit viewer, and wheel-centred SI meshes for contact checks."""
import math
import struct
import numpy as np
from .crown import tire_and_rim

SECTORS = 192

def tessellate(b, shape):
    # Keep the meridian and holes smooth even in the wheel-only view.
    b.BRepMesh_IncrementalMesh(shape, .065, False, .16, True)
    return b.mesh(shape)


def wheel_mesh(b, body):
    tire, rim = tire_and_rim(b, body)
    tread, metal = tessellate(b, tire), tessellate(b, rim)
    n = len(tread["v"]) // 3
    return {"v":tread["v"]+metal["v"], "i":tread["i"]+[j+n for j in metal["i"]],
            "tireVertices":n,"tireIndices":len(tread["i"])}


def tire_arrays(body, z):
    vertices = np.array(body["v"][:3*body["tireVertices"]]).reshape(-1,3)
    vertices[:,2] -= z
    return vertices, np.array(body["i"][:body["tireIndices"]]).reshape(-1,3)


def contact_arrays(profile, sectors=SECTORS, *, angles=None):
    """Convex outer support surface with filled side caps. Wheel axis +Y."""
    t = profile.transition
    if angles is None:
        angles = np.r_[np.linspace(-math.pi/2,-t,15)[:-1], np.linspace(-t,t,29),
                       np.linspace(t,math.pi/2,15)[1:]]
    elif (not np.isfinite(angles).all() or np.any(np.diff(angles) <= 0)
          or not np.allclose([angles[0], angles[-1]], [-math.pi/2, math.pi/2])):
        raise ValueError("Expected increasing meridian angles between the side caps")
    rings = np.array([profile.point(a) for a in angles])
    theta = np.arange(sectors)*math.tau/sectors
    rows = np.zeros((len(angles),sectors,3))
    rows[:,:,0] = rings[:,1,None]*np.cos(theta)
    rows[:,:,1] = rings[:,0,None]
    rows[:,:,2] = rings[:,1,None]*np.sin(theta)
    vertices = np.vstack((rows.reshape(-1,3), [0,-profile.width/2,0],[0,profile.width/2,0]))
    faces = []
    end = (len(angles)-1)*sectors
    for sector in range(sectors):
        nxt = (sector+1)%sectors
        for j in range(len(angles)-1):
            a,c = j*sectors+sector, j*sectors+nxt
            faces.extend(((a,a+sectors,c+sectors),(a,c+sectors,c)))
        faces.extend(((len(vertices)-2,sector,nxt), (len(vertices)-1,nxt+end,sector+end)))
    return vertices,np.array(faces)


def save_stl_m(file, data):
    vertices,faces = data
    triangles = (vertices[faces]/1000.).astype("<f4")
    norm = np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])
    lengths = np.linalg.norm(norm,axis=1)
    if (lengths <= 0).any():
        raise ValueError("Degenerate triangle in "+file.name)
    records = np.zeros(len(faces),dtype=[("normal","<f4",(3,)),("verts","<f4",(3,3)),("attr","<u2")])
    records["normal"] = norm/lengths[:,None]
    records["verts"] = triangles
    file.write_bytes(b"SwarmCycle crowned tire; metres, axle at origin, spin +Y".ljust(80,b" ")+
                     struct.pack("<I",len(faces))+records.tobytes())
    return verify_stl_m(file)


def verify_stl_m(file):
    buf = file.read_bytes()
    count, = struct.unpack_from("<I",buf,80)
    if len(buf)!=84+count*50:
        raise ValueError("Bad STL length")
    array = np.frombuffer(buf,dtype=[("normal","<f4",(3,)),("verts","<f4",(3,3)),("attr","<u2")],offset=84)
    verts = array["verts"].astype(float)*1000
    v,ids = np.unique(verts.reshape(-1,3),axis=0,return_inverse=True)
    triangles = ids.reshape(-1,3)
    edges = np.concatenate([triangles[:,[k,(k+1)%3]] for k in range(3)])
    directed,counts = np.unique(edges,axis=0,return_counts=True)
    if counts.max()!=1 or not np.array_equal(directed,np.unique(edges[:,::-1],axis=0)):
        raise ValueError("Open edges or winding error in "+file.name)
    normals = np.cross(verts[:,1]-verts[:,0],verts[:,2]-verts[:,0])
    volume = np.einsum('ij,ij->',verts[:,0],normals)/6
    if volume<=0 or (np.einsum('ij,ij->i',normals,array["normal"])<=0).any():
        raise ValueError("Invalid surface orientation")
    return dict(file=file.name,triangles=count,vertices=len(v),volume_mm3=volume,
                bounds_mm=[*v.min(0),*v.max(0)],closed_and_oriented=True)


def export_meshes(b, profile, body_mesh, folder):
    out = folder/"contact"
    out.mkdir(exist_ok=True)
    visual = save_stl_m(out/"tire_visual_m.stl",tire_arrays(body_mesh,b.WHEEL_Z))
    convex = contact_arrays(profile)
    contact = save_stl_m(out/"tire_contact_m.stl",convex)
    # For independent roll and spin, a support point is at the closest azimuth
    # on each ring. Mid-sector is the worst spin, a vertex azimuth the best.
    points = convex[0][:-2:SECTORS]
    rolls = np.linspace(-30,30,1201)
    expected = np.array([profile.contact(a)["axle_height_mm"] for a in rolls])
    c,s = np.cos(np.radians(rolls)),np.sin(np.radians(rolls))
    errors = np.array([expected-(k*c[:,None]*points[:,0]-s[:,None]*points[:,1]).max(1)
                       for k in (1.,math.cos(math.pi/SECTORS))])
    if errors.min() < -1e-6 or errors.max()>.025:
        raise ValueError("Support error exceeds target")
    return dict(visual=visual,contact=contact,coordinate_system="m, wheel centre, Y spin",sectors=SECTORS,
                roll_deg=[-30,30],roll_increment_deg=.05,max_discrete_support_error_mm=errors.max())
