"""Read and tessellate the released electronics STEP in vehicle coordinates (mm)."""
import csv
from functools import cache
from pathlib import Path

from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool
try:
    from OCP.TDF import TDF_LabelSequence
except ImportError:  # OCP 8
    from OCP.collections import Sequence_TDF_Label as TDF_LabelSequence


# Definition names embedded in SwarmCycle_Electronics.step.
RIM = 'MF-022 / 15 mm integral rim'
GATE = 'Battery front gate'
TRAY = 'M7 / thin slide trial'


@cache
def metadata():
    with Path(__file__).with_name('reference.csv').open(encoding='utf-8-sig', newline='') as fp:
        return {row['name']: row for row in csv.DictReader(fp)}


def read(path):
    """The released STEP stores each named part at its installed pose."""
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(path)) != 1 or not reader.Transfer(doc):
        raise OSError(path)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    labels = TDF_LabelSequence()
    tool.GetShapes(labels)
    items = {}
    for i in range(1, labels.Length() + 1):
        label = labels.Value(i)
        if tool.IsAssembly_s(label) or tool.IsReference_s(label):
            continue
        attr = TDataStd_Name()
        if not label.FindAttribute(TDataStd_Name.GetID_s(), attr):
            raise ValueError(f'Unnamed STEP definition at label {i}')
        name = attr.Get().ToExtString()
        if name in items:
            raise ValueError(f'Duplicate STEP definition: {name}')
        items[name] = tool.GetShape_s(label)
    return items


def mesh(shape):
    """Retain the released tessellation, vertex precision and face winding."""
    BRepMesh_IncrementalMesh(shape, .22, False, .28, True)
    cast_face = TopoDS.Face_s if hasattr(TopoDS, 'Face_s') else TopoDS.Face
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    vertices, indices = [], []
    while faces.More():
        face = cast_face(faces.Current())
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is not None:
            offset = len(vertices) // 3 - 1  # OCC uses 1-based node indices
            transform = loc.Transformation()
            for i in range(1, tri.NbNodes() + 1):
                point = tri.Node(i).Transformed(transform)
                vertices.extend(round(c, 3) for c in point.Coord())
            flip = face.Orientation() == TopAbs_REVERSED
            for i in range(1, tri.NbTriangles() + 1):
                a, b, c = tri.Triangle(i).Get()
                if flip:
                    b, c = c, b
                indices.extend((offset + a, offset + b, offset + c))
        faces.Next()
    if not indices:
        raise ValueError('Failed to produce mesh')
    return {'v': vertices, 'i': indices}
