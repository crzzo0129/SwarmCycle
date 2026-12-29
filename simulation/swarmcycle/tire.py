"""SwarmCycle two-arc tire section in mm and convex MuJoCo contact mesh in m."""
from dataclasses import dataclass
import math
import struct

import numpy as np


@dataclass(frozen=True)
class Crown:
    diameter: float = 152.0
    width: float = 46.0
    crown_radius: float = 50.0
    shoulder_radius: float = 7.0
    rim_radius: float = 53.0

    def __post_init__(self):
        if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0
               for v in vars(self).values()):
            raise ValueError("Finite positive tyre dimensions required")
        if not self.shoulder_radius < self.width/2 < self.crown_radius:
            raise ValueError("Expected shoulder radius < half width < crown radius")
        if self.side_r <= self.rim_radius+2:
            raise ValueError("Crown leaves no sidewall above the rim")

    @property
    def center_r(self):
        return self.diameter/2 - self.crown_radius

    @property
    def side_y(self):
        return self.width/2 - self.shoulder_radius

    @property
    def side_r(self):
        return self.center_r + math.sqrt((self.crown_radius-self.shoulder_radius)**2 - self.side_y**2)

    @property
    def transition(self):
        return math.asin(self.side_y/(self.crown_radius-self.shoulder_radius))

    @property
    def join_y(self):
        return self.crown_radius*math.sin(self.transition)

    def point(self, normal):
        """Surface point (y, r) at signed meridian normal angle, from the equator."""
        if not math.isfinite(normal) or abs(normal) > math.pi/2+1e-12:
            raise ValueError("Meridian normal must be within +/-90 degrees")
        if abs(normal) <= self.transition:
            yc, rc, radius = 0., self.center_r, self.crown_radius
        else:
            yc, rc, radius = math.copysign(self.side_y,normal), self.side_r, self.shoulder_radius
        return yc+radius*math.sin(normal), rc+radius*math.cos(normal)

    def radius(self, y):
        if not math.isfinite(y) or abs(y)>self.width/2:
            raise ValueError("Axial station outside tyre")
        if abs(y) <= self.join_y:
            return self.center_r + math.sqrt(self.crown_radius**2-y*y)
        return self.side_r + math.sqrt(max(0.,self.shoulder_radius**2-(abs(y)-self.side_y)**2))

    def summary(self):
        return dict(diameter_mm=self.diameter, width_mm=self.width,
                    crown_radius_mm=self.crown_radius, shoulder_radius_mm=self.shoulder_radius,
                    crown_center_r_mm=self.center_r, rim_radius_mm=self.rim_radius,
                    join_y_r_mm=list(self.point(self.transition)), join_normal_deg=math.degrees(self.transition),
                    shoulder_center_y_r_mm=[self.side_y,self.side_r],
                    meridian_y_r_mm=[[y,self.radius(y)] for y in [0,5,10,15,self.join_y,20,self.width/2] if y<=self.width/2])


def contact_arrays(profile, sectors, *, angles=None):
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
